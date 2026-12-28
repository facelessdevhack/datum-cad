//! What holds each BODY of an assembly, where a member of it is a group that is moved as a whole.
//! Without a kernel: a point is on the box that it is nearest to.

use datum_core::assembly::{build_graph, loose_parts, solve, LooseReason};
use datum_core::bodies::loose_bodies;
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_core::pipeline::compile;

/// How far (mm) a point is from a box that is only moved.
fn away(design: &Design, shape: ShapeId, p: [f64; 3]) -> Option<f64> {
    let (mut id, mut p) = (shape, p);
    loop {
        let shape = &design.shapes[id.0];
        match &shape.kind {
            ShapeKind::Translate { dx, dy, dz } => {
                p = [p[0] - dx.value, p[1] - dy.value, p[2] - dz.value];
                id = shape.inputs[0];
            }
            ShapeKind::Box { dx, dy, dz } => {
                let size = [dx.value, dy.value, dz.value];
                let off = (0..3).map(|i| (-p[i]).max(p[i] - size[i]).max(0.0).powi(2));
                return Some(off.sum::<f64>().sqrt());
            }
            _ => return None,
        }
    }
}

/// The parts that `datum assembly` calls loose (`LOOSE`) or not proven to be held (`UNPROVEN`), each with
/// what it says of it. `Err`: the codes of a design that is refused.
fn told(source: &str) -> Result<Vec<String>, Vec<String>> {
    told_with(source, None)
}

/// Which body of a group a point is on.
type IsOn = fn(&[(ShapeId, [f64; 3])]) -> Option<usize>;

/// [`told`], with an answer in place of the one that the boxes give.
fn told_with(source: &str, is_on: Option<IsOn>) -> Result<Vec<String>, Vec<String>> {
    let compiled = compile(source);
    if !compiled.accepted() {
        let codes = compiled.diagnostics.into_iter().filter_map(|d| d.code);
        return Err(codes.collect());
    }
    let root = compiled.emits[0].shape.expect("a shape");
    let design = compiled.design.expect("a design").scoped_to(root);
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let members = loose_parts(&design, &graph, &solved);
    let nearest = &mut |bodies: &[(ShapeId, [f64; 3])]| {
        if let Some(is_on) = is_on {
            return is_on(bodies);
        }
        let away = bodies.iter().map(|&(shape, p)| away(&design, shape, p));
        let away: Vec<f64> = away.collect::<Option<_>>()?;
        let on = (0..away.len()).filter(|&i| away[i] < 1e-6);
        let on: Vec<usize> = on.collect();
        (on.len() == 1).then(|| on[0])
    };
    let bodies = loose_bodies(&design, &graph, &solved, &[], &members, nearest);
    let named = |l: datum_core::assembly::LoosePart| {
        let tag = match l.reason {
            LooseReason::PendingRetention => "UNPROVEN",
            _ => "LOOSE",
        };
        let detail = l.detail.unwrap_or_default();
        format!("{tag} #{} {detail}", l.member)
    };
    Ok(members.loose.into_iter().chain(bodies).map(named).collect())
}

/// The names of what is loose, in the order of the report.
fn loose(source: &str) -> Vec<String> {
    let told = told(source).unwrap_or_else(|codes| panic!("refused {codes:?}: {source}"));
    let name = |line: &String| line.split('`').nth(1).unwrap_or(line).to_string();
    told.iter().map(name).collect()
}

/// A plate and boxes of 4 mm that stand on it (z = 5): `plug` x = 3..7, y = 3..7, `bracket` right of it
/// (x = 7..11), `tail` right of that one, `other` behind the plug (y = 7..11), `arm` right of `other`.
fn on_the_plate(joints: &str, group: &str, emits: &str) -> String {
    format!(
        r#"
struct S {{ d: Length }}
fn up(x: Length, y: Length) -> Solid {{
    let at = move(cylinder(0.5mm, 0.2mm, datum_z()), x, y, 5mm);
    return at;
}}
fn side(x: Length, y: Length) -> Solid {{
    let at = move(rotate(cylinder(0.5mm, 0.2mm, datum_z()), 0, 1, 0, 90deg), x, y, 7mm);
    return at;
}}
fn main() {{
    process fdm;
    let plate = box(30mm, 30mm, 5mm);
    let plug = reference(move(box(4mm, 4mm, 4mm), 3mm, 3mm, 5mm));
    let other = reference(move(box(4mm, 4mm, 4mm), 3mm, 7mm, 5mm));
    let bracket = move(box(4mm, 4mm, 4mm), 7mm, 3mm, 5mm);
    let arm = move(box(4mm, 4mm, 4mm), 7mm, 7mm, 5mm);
    let tail = move(box(4mm, 4mm, 4mm), 11mm, 3mm, 5mm);
    {group}
    {joints}
    emit assembly({emits});
}}
"#
    )
}

/// `kind` between two interfaces that no other joint has, both at the marker `at`.
fn joint(kind: &str, a: &str, b: &str, at: &str) -> String {
    let name: String = format!("{kind}{a}{b}{at}")
        .chars()
        .filter(char::is_ascii_alphanumeric)
        .collect();
    let side = |of: &str, d: &str| format!("provide({of}.{name}, S {{ d: {d}mm }}, {at})");
    let last = match kind {
        "bolt" => ", cap_screw(M3, 8)",
        "pivot" => ", 0deg, 10deg, 0deg",
        "slide" | "rail" => ", 0mm, 1mm",
        _ => "",
    };
    format!("{kind}({}, {}{last});\n", side(a, "3.4"), side(b, "3.8"))
}

fn attach_plug() -> String {
    joint("attach", "plate", "plug", "up(5mm, 5mm)")
}

fn glue_plug_bracket() -> String {
    joint("glue", "plug", "bracket", "side(7mm, 5mm)")
}

fn glue_bracket_tail() -> String {
    joint("glue", "bracket", "tail", "side(11mm, 5mm)")
}

fn glue_plate_bracket() -> String {
    joint("glue", "plate", "bracket", "up(9mm, 5mm)")
}

const UNIT: &str = "let unit = move(union(bracket, plug), 0mm, 0mm, 0mm);";

/// The assembly with its members in every order.
fn orders(members: &[&str]) -> Vec<String> {
    match members {
        [] => vec![String::new()],
        _ => (0..members.len())
            .flat_map(|first| {
                let mut rest = members.to_vec();
                let first = rest.remove(first);
                let rest = orders(&rest).into_iter();
                rest.map(move |r| [first, &r].join(if r.is_empty() { "" } else { ", " }))
            })
            .collect(),
    }
}

// Value: protects=a made body of a group that is moved as a whole, which no connector holds, is loose and named,
// whatever holds the bodies beside it and whichever member is listed first; fails_when=a connector to one body,
// or an `attach`, holds all of the member; why_new=#424, #433, #434; seam=-; no_claim=-
#[test]
fn a_connector_holds_the_body_that_it_is_on_and_not_those_beside_it() {
    let glue_plug = joint("glue", "plate", "plug", "up(4mm, 5mm)");
    let displaced = "let unit = union(bracket, plug);
        let far = move(plug, 0mm, 12mm, 0mm);
        let copy = move(bracket, 0mm, 9mm, 0mm);
        let two = move(union(copy, far), 0mm, 0mm, 0mm);";
    let nested = "let pair = move(union(bracket, tail), 0mm, 0mm, 0mm);
        let unit = move(union(plug, pair), 0mm, 0mm, 0mm);";
    let glue_pair = joint("glue", "plug", "pair", "side(7mm, 5mm)");
    for (joints, group, members, expected) in [
        // #424, #433, and two made ones.
        (
            attach_plug(),
            UNIT,
            &["plate", "unit"][..],
            &["bracket"][..],
        ),
        (glue_plug, UNIT, &["plate", "unit"], &["bracket"]),
        (
            glue_plate_bracket(),
            "let unit = move(union(bracket, tail), 0mm, 0mm, 0mm);",
            &["plate", "unit"],
            &["tail"],
        ),
        (
            attach_plug(),
            "let unit = rotate(move(union(bracket, plug), 0mm, 0mm, 1mm), 0, 0, 1, 180deg);",
            &["plate", "unit"],
            &["bracket"],
        ),
        // It is glued to a bought one that nothing holds.
        (
            attach_plug() + &joint("glue", "other", "arm", "side(7mm, 9mm)"),
            "let unit = move(union(plug, other, arm), 0mm, 0mm, 0mm);",
            &["plate", "unit"],
            &["arm"],
        ),
        // The glue is between the originals; the copies are drawn apart.
        (
            attach_plug()
                + &glue_plug_bracket()
                + &joint("attach", "plate", "far", "up(5mm, 17mm)"),
            displaced,
            &["plate", "unit", "two"],
            &["copy"],
        ),
        // On the group as a whole, which is on the bracket.
        (
            attach_plug() + &glue_pair,
            nested,
            &["plate", "unit"],
            &["tail"],
        ),
        (
            attach_plug() + &glue_pair,
            "let pair = union(bracket, tail);
             let unit = move(union(plug, pair), 0mm, 0mm, 0mm);",
            &["plate", "unit"],
            &["tail"],
        ),
        // Two that hang on each other only, one of them a member of its own.
        (
            attach_plug() + &glue_bracket_tail(),
            UNIT,
            &["plate", "unit", "tail"],
            &["bracket", "tail"],
        ),
        // Beside a bought one, and all others are bought: the ground says nothing of it either.
        (
            joint("glue", "plug", "other", "up(5mm, 7mm)"),
            "let unit = move(union(bracket, plug), 0mm, 0mm, 0mm);",
            &["other", "unit"],
            &["bracket"],
        ),
        // A pocket that is only cut with the plug.
        (
            attach_plug(),
            "let seat = cut(move(box(8mm, 8mm, 9mm), 1mm, 1mm, 5mm), plug);
             let unit = move(union(seat, plug), 0mm, 0mm, 0mm);",
            &["plate", "unit"],
            &["seat"],
        ),
    ] {
        for (i, emits) in orders(members).iter().enumerate() {
            let source = on_the_plate(&joints, group, emits);
            let found = loose(&source);
            match i {
                0 => assert_eq!(found, expected, "{source}"),
                _ => assert!(!found.is_empty(), "{source}"),
            }
        }
    }
}

// Value: protects=an `attach` of one reference to two made parts holds neither of them to the other;
// fails_when=it counts as what holds the part of its first operand; why_new=#434; seam=-; no_claim=-
#[test]
fn an_attach_does_not_join_the_two_parts_that_a_reference_is_attached_to() {
    let both = attach_plug() + &joint("attach", "bracket", "plug", "up(7mm, 5mm)");
    for emits in orders(&["plate", "plug", "bracket"]) {
        let source = on_the_plate(&both, "", &emits);
        assert_eq!(loose(&source).len(), 1, "{source}");
        let glued = on_the_plate(&(both.clone() + &glue_plate_bracket()), "", &emits);
        assert_eq!(loose(&glued), [""; 0], "{glued}");
    }
    // One part and what is attached to it are one thing, whichever is listed first.
    for emits in orders(&["plate", "plug"]) {
        assert_eq!(
            loose(&on_the_plate(&attach_plug(), "", &emits)),
            [""; 0],
            "{emits}"
        );
    }
}

// Value: protects=a made body in a moved group with a connector of its own to something that is held, directly or over
// others, is held, in every order of the members; fails_when=a group with a made body is refused, or the ground has to be
// listed first; why_new=#424, #433; seam=-; no_claim=-
#[test]
fn a_body_that_is_joined_to_something_held_is_held() {
    let servo = "let horn = move(box(1mm, 4mm, 4mm), 7mm, 3mm, 5mm);
        let servo = reference(union(plug, horn));
        let block = move(box(4mm, 4mm, 4mm), 8mm, 3mm, 5mm);
        let unit = move(union(block, servo), 0mm, 0mm, 0mm);";
    let far = "let away = box(4mm, 4mm, 4mm);
        let unit = move(union(plug, away), 0mm, 0mm, 0mm);";
    let seat =
        "glue(provide(plug.right, S { d: 1mm }, side(7mm, 5mm)), provide(away.left, S { d: 1mm }, \
        move(rotate(cylinder(0.5mm, 0.2mm, datum_z()), 0, 1, 0, 90deg), 0mm, 2mm, 2mm)));";
    let nested = "let pair = move(union(bracket, tail), 0mm, 0mm, 0mm);
        let unit = move(union(plug, pair), 0mm, 0mm, 0mm);";
    let flat = "let pair = union(bracket, tail);
        let unit = move(union(plug, pair), 0mm, 0mm, 0mm);";
    let glue_pair = joint("glue", "plug", "pair", "side(7mm, 5mm)");
    let both = "let pair = move(union(plug, other), 0mm, 0mm, 0mm);";
    for (joints, group, members) in [
        (
            attach_plug() + &glue_plug_bracket(),
            UNIT,
            &["plate", "unit"][..],
        ),
        (
            attach_plug() + &glue_plate_bracket(),
            UNIT,
            &["plate", "unit"],
        ),
        // Over a third part.
        (
            attach_plug() + &glue_bracket_tail() + &joint("glue", "plate", "tail", "up(13mm, 5mm)"),
            UNIT,
            &["plate", "unit", "tail"],
        ),
        // A part that is set down is held by its weight, and so is what is glued to it.
        (
            attach_plug() + &glue_bracket_tail() + &joint("rest", "plate", "tail", "up(13mm, 5mm)"),
            UNIT,
            &["plate", "unit", "tail"],
        ),
        // One body of a made and a bought one.
        (
            attach_plug() + &glue_plate_bracket(),
            "let unit = fuse(bracket, plug);",
            &["plate", "unit"],
        ),
        // An interface on the group as a whole.
        (
            attach_plug() + &glue_bracket_tail() + &glue_pair,
            nested,
            &["plate", "unit"],
        ),
        (
            attach_plug() + &glue_bracket_tail() + &glue_pair,
            flat,
            &["plate", "unit"],
        ),
        // A group that is bought as a whole is one thing.
        (
            attach_plug() + &joint("glue", "horn", "block", "side(8mm, 5mm)"),
            servo,
            &["plate", "unit"],
        ),
        (
            joint("attach", "plate", "servo", "up(5mm, 5mm)")
                + &joint("glue", "servo", "block", "side(8mm, 5mm)"),
            servo,
            &["plate", "unit"],
        ),
        // An `attach` on a group of bought ones fixes all of them, and bought ones are not asked for.
        (
            joint("attach", "plate", "pair", "up(5mm, 5mm)")
                + &joint("glue", "other", "arm", "side(7mm, 9mm)"),
            both,
            &["plate", "pair", "arm"],
        ),
        (attach_plug(), both, &["plate", "pair"]),
        // The glue moves the block to the plug inside of the group.
        (attach_plug() + seat, far, &["plate", "unit"]),
        // A moved copy of a group has the glue that is in it.
        (
            attach_plug() + &glue_plug_bracket() + &joint("glue", "plate", "two", "up(5mm, 14mm)"),
            "let unit = union(bracket, plug);
             let two = move(unit, 0mm, 9mm, 0mm);",
            &["plate", "unit", "two"],
        ),
    ] {
        for emits in orders(members) {
            let source = on_the_plate(&joints, group, &emits);
            assert_eq!(loose(&source), [""; 0], "{source}");
        }
    }
}

// Value: protects=a group that is moved as a whole gets the answer that its parts get one by one, whichever connector
// is between them; fails_when=a kind of connector counts for more or less in a group; why_new=#433; seam=-;
// no_claim=whether a nest in a group holds (it is told as not proven)
#[test]
fn a_group_gets_the_answer_of_its_parts_one_by_one() {
    let on = |kind: &str, y: &str| joint(kind, "bracket", "tail", &format!("side(11mm, {y})"));
    let kinds = [
        "glue",
        "panel_mount",
        "bolt",
        "nest",
        "pivot",
        "slide",
        "rail",
    ];
    let one = |kind: &&str| (kind.to_string(), on(kind, "5mm"));
    let two = (
        "two bolts".to_string(),
        on("bolt", "4mm") + &on("bolt", "6mm"),
    );
    let none = ("nothing".to_string(), String::new());
    let mut decided = Vec::new();
    for (kind, between) in kinds.iter().map(one).chain([two, none]) {
        let joints = glue_plate_bracket() + &between;
        let tags = |group: &str, emits: &str| -> Vec<String> {
            let told = told(&on_the_plate(&joints, group, emits));
            let told = told.unwrap_or_else(|codes| panic!("{kind}: {codes:?}"));
            let tag = |line: String| line.split(' ').next().unwrap_or_default().to_string();
            told.into_iter().map(tag).collect()
        };
        let apart = tags("", "plate, bracket, tail");
        let unit = "let unit = move(union(bracket, tail), 0mm, 0mm, 0mm);";
        let mut group = tags(unit, "plate, unit");
        if matches!(kind.as_str(), "pivot" | "rail") {
            // Whether the part can slide off at the ends is a question to the geometry, asked of members.
            assert_eq!(
                (&apart[..], &group[..]),
                (&["UNPROVEN".to_string()][..], &[][..])
            );
            group = apart.clone();
        }
        assert_eq!(apart, group, "{kind}");
        decided.push((kind, apart.first().cloned().unwrap_or_default()));
    }
    let loose = decided.iter().filter(|(_, t)| t == "LOOSE");
    let loose: Vec<&str> = loose.map(|(kind, _)| kind.as_str()).collect();
    // (One bolt and a round slide leave the turn about their axis free.)
    assert_eq!(loose, ["bolt", "slide", "nothing"]);
}

// Value: protects=a whole machine of printed screws, pivots, panel mounts or slots that is moved as one group beside a
// plate is held; fails_when=a connector inside of a group is not seen; why_new=#433; seam=-; no_claim=-
#[test]
fn the_machines_of_the_examples_are_held_as_one_group() {
    for name in ["robot_arm", "panel_mount_nut", "laser_slot_stand"] {
        let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/");
        let source = std::fs::read_to_string(format!("{folder}{name}.datum")).expect("an example");
        let (before, after) = source.rsplit_once("assembly(").expect("an assembly");
        let (start, word) = before.rsplit_once('\n').expect("a line");
        let (parts, rest) = after.split_once(')').expect("its members");
        let first = parts.split(',').next().expect("a member").trim();
        let machine = |group: &str| {
            format!(
                "struct At {{ d: Length }}\n{start}
    let mark = cylinder(1mm, 1mm, datum_z());
    let beside = move(box(5mm, 5mm, 5mm), 900mm, 0mm, 0mm);
    glue(provide(beside.at, At {{ d: 1mm }}, mark), provide({first}.at, At {{ d: 1mm }}, mark));
{word}assembly(beside, {group}){rest}"
            )
        };
        let group = machine(&format!("move(union({parts}), 0mm, 0mm, 0mm)"));
        assert_eq!(loose(&group), [""; 0], "{name}");
        let last = parts.trim_end().rsplit(',').next().expect("a member");
        assert_ne!(last.trim(), first, "{name}");
    }
}

// Value: protects=a part that only the mark of its group makes bought can be attached where the group is moved together
// with a made part; fails_when=`attach` asks whether the whole member is bought; why_new=#424; seam=-; no_claim=-
#[test]
fn a_part_of_a_marked_group_is_attached_beside_a_made_one() {
    let source = on_the_plate(
        &(attach_plug() + &glue_plate_bracket()),
        "let unit = move(union(bracket, reference(union(plug))), 0mm, 0mm, 0mm);",
        "plate, unit",
    )
    .replace("let plug = reference(", "let plug = (");
    assert_eq!(told(&source), Ok(Vec::new()));
}

/// A pocket in a block and a part that stands in it, joined there by `kind`: a `pair` that is placed as in `placed`.
fn pocketed(kind: &str, placed: &str) -> String {
    format!(
        r#"
struct S {{ d: Length }}
fn main() {{
    process fdm;
    let pocket = move(box(10mm, 10mm, 2mm), 10mm, 10mm, 8mm);
    let base = cut(box(30mm, 30mm, 10mm), pocket);
    let insert = box(9.8mm, 9.8mm, 4mm);
    {kind}(provide(base.seat, S {{ d: 1mm }}, move(box(1mm, 1mm, 1mm), 15mm, 15mm, 8mm)),
        provide(insert.foot, S {{ d: 1mm }}, move(box(1mm, 1mm, 1mm), 4.9mm, 4.9mm, 0mm)));
    let pair = union(base, insert);
    let a = move(pair, 0mm, 0mm, 0mm);
    let b = move(pair, 30mm, 0mm, 0mm);
    {placed}
}}
"#
    )
}

// Value: protects=a part that only sits in a nest inside of a moved group is told as not proven to be held, also where
// that group is the only member, and in each place of a group that is placed twice, while a glue there holds it in
// each; fails_when=nobody asks what is in the group; why_new=#439; seam=seating::Joined; no_claim=a nest that is closed
// by a cover in the group is not proven either
#[test]
fn a_nest_inside_of_a_moved_group_is_not_taken_for_a_hold() {
    let alone = told(&pocketed("nest", "emit assembly(a);")).expect("accepted");
    assert_eq!(alone.len(), 1, "{alone:?}");
    assert!(
        alone[0].starts_with("UNPROVEN #0 `insert` in the group `a`"),
        "{alone:?}"
    );
    assert_eq!(told(&pocketed("glue", "emit assembly(a);")), Ok(vec![]));
    // The group itself emitted, as a print or a picture, is no assembly.
    assert_eq!(told(&pocketed("nest", "emit a;")), Ok(vec![]));
    let apart = told(&pocketed("nest", "emit assembly(base, insert);")).expect("accepted");
    assert!(apart[0].starts_with("UNPROVEN #1"), "{apart:?}");
    let beside = "glue(provide(a.r, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 15mm, 5mm)),
        provide(b.l, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 15mm, 5mm)));
        emit assembly(a, b);";
    // (The two blocks are what touches there, the first part of each group.)
    let twice = |kind: &str| told_with(&pocketed(kind, beside), Some(|_| Some(0)));
    let nested = twice("nest").expect("accepted");
    assert_eq!(nested.len(), 2, "{nested:?}");
    for (line, member) in nested.iter().zip([
        "#0 `insert` in the group `a`",
        "#1 `insert` in the group `b`",
    ]) {
        assert!(
            line.starts_with(&format!("UNPROVEN {member}")),
            "{nested:?}"
        );
    }
    assert_eq!(twice("glue"), Ok(vec![]));
}
