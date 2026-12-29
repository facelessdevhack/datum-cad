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
            match told(&source) {
                _ if i == 0 => assert_eq!(loose(&source), expected, "{source}"),
                Ok(found) => assert!(!found.is_empty(), "{source}"),
                // (The plate would have to go to the plug that the group turned, and nothing joins the two to the
                // first part. The same parts in a list are refused so, too.)
                Err(codes) => assert_eq!(codes, ["E0338"], "{source}"),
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

// Value: protects=an `attach` holds only from a made part to a bought one, and the answer is the same whichever
// member is listed first; fails_when=the first part of the list is the only one that the others may hang on;
// why_new=#424, #434; seam=-; no_claim=which of two parts that hang on nothing is named
#[test]
fn the_order_of_the_members_says_nothing_about_what_an_attach_holds() {
    let glue_plug = joint("glue", "plate", "plug", "up(4mm, 5mm)");
    let bracket_has_plug = joint("attach", "bracket", "plug", "side(7mm, 5mm)");
    // A bracket with a bought part on it that a plate is glued to.
    let chain = glue_plug + &bracket_has_plug;
    // Two made parts with the same bought one on them, and nothing else.
    let both = attach_plug() + &bracket_has_plug;
    // Each with a bought one on it, and those two are attached to each other.
    let over_two = attach_plug()
        + &joint("attach", "plug", "other", "up(5mm, 7mm)")
        + &joint("attach", "bracket", "other", "side(7mm, 9mm)");
    let grouped = "let unit = move(union(plug, bracket), 0mm, 0mm, 0mm);";
    for (joints, group, members, held) in [
        (&chain, "", &["plate", "plug", "bracket"][..], true),
        (&chain, grouped, &["plate", "unit"], true),
        (&both, "", &["plate", "plug", "bracket"], false),
        (&both, grouped, &["plate", "unit"], false),
        (&over_two, "", &["plate", "plug", "other", "bracket"], false),
        (
            &over_two,
            "let unit = move(union(plug, other), 0mm, 0mm, 0mm);",
            &["plate", "unit", "bracket"],
            false,
        ),
    ] {
        for emits in orders(members) {
            let source = on_the_plate(joints, group, &emits);
            assert_eq!(loose(&source).is_empty(), held, "{source}");
        }
    }
    // One bolt to a part that is glued to the bought one on the plate: held as seen from the plate, which the
    // `attach` holds from. And one bolt between a part and all the rest, which is free from either side.
    let looped =
        attach_plug() + &joint("bolt", "plate", "bracket", "up(9mm, 5mm)") + &glue_plug_bracket();
    let one_bolt = attach_plug()
        + &joint("bolt", "bracket", "plug", "side(7mm, 5mm)")
        + &joint("glue", "plug", "tail", "side(11mm, 5mm)")
        + &joint("bolt", "plate", "tail", "up(13mm, 4mm)")
        + &joint("bolt", "plate", "tail", "up(13mm, 6mm)");
    // Bought parts alone, whose copy that nothing is on is moved along.
    let copies = joint("glue", "plug", "other", "side(5mm, 7mm)")
        + &joint("glue", "plate", "pats", "up(5mm, 5mm)");
    let rows = "let unit = move(union(plug, other), 0mm, 0mm, 0mm);
        let pats = linear_pattern(unit, 2, 20mm, datum_z());";
    for (joints, group, members, held) in [
        (&looped, "", &["plate", "plug", "bracket"][..], true),
        (&one_bolt, "", &["plate", "plug", "bracket", "tail"], false),
        (&copies, rows, &["plate", "pats"], true),
    ] {
        for emits in orders(members) {
            let source = on_the_plate(joints, group, &emits);
            assert_eq!(loose(&source).is_empty(), held, "{source}");
        }
    }
    // A bought part that is listed first by itself and has no connector stays the ground: the others are
    // told, and it is not.
    let source = on_the_plate(&glue_plate_bracket(), "", "other, plate, bracket");
    let found = told(&source).expect("accepted");
    assert_eq!(found.len(), 2, "{found:?}");
    assert!(
        found.iter().all(|line| !line.starts_with("LOOSE #0")),
        "{found:?}"
    );
}

// Value: protects=a bought part that one bolt leaves turning is loose inside of a group as it is outside;
// fails_when=a bought part that hangs on the ground is never named; why_new=#433; seam=-; no_claim=a bought part
// of a group that no connector is on is moved with the group and not named
#[test]
fn a_bought_part_that_can_turn_is_loose_in_a_group_too() {
    let joints = glue_plate_bracket() + &joint("bolt", "plate", "plug", "up(5mm, 5mm)");
    for (group, emits) in [("", "plate, bracket, plug"), (UNIT, "plate, unit")] {
        let source = on_the_plate(&joints, group, emits);
        let told = told(&source).expect("accepted");
        assert_eq!(told.len(), 1, "{source}");
        assert!(
            told[0].starts_with("LOOSE") && told[0].contains("rank 5/6"),
            "{told:?}"
        );
    }
}

// Value: protects=an interface on a group inside of a mirrored group is found on its part, so a group that is glued
// all through passes; fails_when=the frame is looked for through the mirror; why_new=a right design was not proven;
// seam=-; no_claim=two copies of one group in one member are refused before (E0336)
#[test]
fn a_mirrored_group_that_is_glued_all_through_is_held() {
    let group = "let pair = union(bracket, tail);
        let unit = mirror(union(plug, pair), 1, 0, 0);";
    let joints = glue_bracket_tail()
        + &joint("glue", "plug", "pair", "side(7mm, 5mm)")
        + &joint("glue", "plate", "unit", "up(-5mm, 5mm)");
    let source = on_the_plate(&joints, group, "plate, unit")
        .replace("let plug = reference(", "let plug = (");
    assert_eq!(told(&source), Ok(Vec::new()), "{source}");
}

// Value: protects=each copy of a pattern is a part of its own, as the parts that are listed one by one are;
// fails_when=a connector to one copy holds all of them; why_new=a false pass around the group rule; seam=-;
// no_claim=-
#[test]
fn the_copies_of_a_pattern_are_held_each_by_its_own_connector() {
    let joints = joint("glue", "plate", "pats", "up(9mm, 5mm)");
    for (group, expected) in [
        (
            "let unit = move(union(bracket, tail), 0mm, 0mm, 0mm);
             let pats = linear_pattern(unit, 2, 20mm, datum_z());",
            &[
                "`tail` in the group `pats` (copy 1)",
                "`bracket` in the group `pats` (copy 2)",
                "`tail` in the group `pats` (copy 2)",
            ][..],
        ),
        (
            "let pats = move(linear_pattern(bracket, 3, 20mm, datum_z()), 0mm, 0mm, 0mm);",
            &[
                "in the group `pats` (copy 2)",
                "in the group `pats` (copy 3)",
            ],
        ),
    ] {
        let source = on_the_plate(&joints, group, "plate, pats");
        let told = told(&source).expect("accepted");
        assert_eq!(told.len(), expected.len(), "{told:?}");
        for (line, name) in told.iter().zip(expected) {
            assert!(line.starts_with("LOOSE") && line.contains(name), "{told:?}");
        }
    }
    // One connector for each copy holds it, and copies that are bought are fixed by one `attach`.
    let one = "let pats = linear_pattern(bracket, 2, 20mm, datum_z());";
    let at = "move(cylinder(0.5mm, 0.2mm, datum_z()), 9mm, 5mm, 25mm)";
    let second = format!(
        "glue(provide(plate.second, S {{ d: 1mm }}, {at}), provide(pats.second, S {{ d: 1mm }}, {at}));"
    );
    let source = on_the_plate(&(joints + &second), one, "plate, pats");
    assert_eq!(told(&source), Ok(Vec::new()), "{source}");
    let bought = "let pats = linear_pattern(plug, 2, 20mm, datum_z());";
    let fixed = joint("attach", "plate", "pats", "up(5mm, 5mm)");
    let source = on_the_plate(&fixed, bought, "plate, pats");
    assert_eq!(told(&source), Ok(Vec::new()), "{source}");
}

/// `plate` and `n` boxes of 1 mm, and an `attach` to a made part that only a marked group has beside it.
fn many(n: usize) -> String {
    let mut body = String::new();
    let mut members = vec!["plate".to_string(), "note".into(), "one".into()];
    for i in 0..n {
        let x = 50 + 2 * i;
        body += &format!("let m{i} = move(box(1mm, 1mm, 1mm), {x}mm, 0mm, 0mm);\n");
        members.push(format!("m{i}"));
    }
    body += "let one = move(box(2mm, 2mm, 2mm), 0mm, 40mm, 0mm);
        let two = move(box(2mm, 2mm, 2mm), 4mm, 40mm, 0mm);
        let note = reference(union(one, two));";
    body += &joint("attach", "plate", "one", "up(1mm, 1mm)");
    on_the_plate("", &body, &members.join(", "))
}

// Value: protects=the bound on the bodies counts bodies, and past it the `attach` is still refused and the assembly
// says that it was not looked at; fails_when=the assembly counts as a body, or the check is skipped; why_new=a made
// part passed `check`; seam=-; no_claim=-
#[test]
fn the_bound_on_the_bodies_skips_nothing() {
    for (n, number) in [(1997, false), (1998, true)] {
        let compiled = compile(&many(n));
        let refused = compiled.diagnostics.iter();
        let refused: Vec<_> = refused
            .filter(|d| d.code.as_deref() == Some("E0782"))
            .collect();
        assert_eq!(refused.len(), 1, "{n}: {:?}", compiled.diagnostics);
        let says = refused[0].message.contains("more than 2000 bodies");
        assert_eq!(says, number, "{n}: {}", refused[0].message);
    }
}

// Value: protects=two long rows that are glued at a seam where nobody can tell the part are answered in time;
// fails_when=each pair of the two rows gets a connector of its own; why_new=the work grew with the fourth power of
// the rows; seam=-; no_claim=how long it takes
#[test]
fn an_unclear_joint_between_two_rows_makes_no_connector_for_each_pair() {
    const ROW: usize = 600;
    let mut body = String::new();
    for i in 0..ROW {
        let x = 2 * i;
        body += &format!("let a{i} = move(box(2mm, 2mm, 2mm), {x}mm, 0mm, 0mm);\n");
        body += &format!("let b{i} = move(box(2mm, 2mm, 2mm), {x}mm, 2mm, 0mm);\n");
    }
    for row in ["a", "b"] {
        let parts: Vec<String> = (0..ROW).map(|i| format!("{row}{i}")).collect();
        body += &format!(
            "let r{row} = move(union({}), 0mm, 0mm, 0mm);\n",
            parts.join(", ")
        );
    }
    body += &joint("glue", "ra", "rb", "up(600mm, 2mm)");
    let source = on_the_plate("", &body, "ra, rb");
    let (send, done) = std::sync::mpsc::channel();
    std::thread::spawn(move || send.send(told_with(&source, Some(|_| None))));
    let told = done.recv_timeout(std::time::Duration::from_secs(240));
    let told = told.expect("in time").expect("accepted");
    // All but the ground: one of the first row may be what is glued, and the second row hangs on it.
    assert_eq!(told.len(), 2 * ROW - 1);
}
