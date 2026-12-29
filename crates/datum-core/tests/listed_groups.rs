//! What `CompileResult::into_machine` makes of a group that is moved as a whole: the design of the same parts in a
//! list, standing somewhere else. Without a kernel: a point is on the box that it is nearest to.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::assembly::{build_graph_for, leaf_members, member_display_names, solve, Transform};
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_core::pipeline::{compile, CompileResult};

/// How far (mm) a point is from a box that is only moved.
fn away(design: &Design, shape: ShapeId, p: [f64; 3]) -> Option<f64> {
    let shape = &design.shapes[shape.0];
    match &shape.kind {
        ShapeKind::Translate { dx, dy, dz } => {
            let p = [p[0] - dx.value, p[1] - dy.value, p[2] - dz.value];
            away(design, shape.inputs[0], p)
        }
        ShapeKind::Box { dx, dy, dz } => {
            let size = [dx.value, dy.value, dz.value];
            let off = (0..3).map(|i| (-p[i]).max(p[i] - size[i]).max(0.0).powi(2));
            Some(off.sum::<f64>().sqrt())
        }
        _ => None,
    }
}

fn machine(body: &str) -> CompileResult {
    datum_core::bodies::measure_with(|design, bodies| {
        let all = bodies.iter();
        all.map(|&(shape, p)| away(design, shape, p)).collect()
    });
    let source = format!(
        "struct S {{ d: Length }}\nfn at(x: Length, y: Length, z: Length) -> Solid {{ \
         return move(cylinder(1mm, 1mm, datum_z()), x, y, z); }}\nfn main() {{\n    process fdm;\n{body}}}\n"
    );
    let result = compile(&source);
    assert!(result.accepted(), "{:?}\n{source}", result.diagnostics);
    result.into_machine()
}

/// The members of the last deliverable by name, and where each stands.
fn stand(result: &CompileResult) -> Vec<(String, Option<Transform>)> {
    let design = result.design.as_ref().expect("a design");
    let root = result.emits.last().and_then(|e| e.shape).expect("a shape");
    let graph = build_graph_for(design, root);
    let solved = solve(design, &graph);
    let names = member_display_names(design, &graph).into_iter();
    let placed = (0..graph.parts.len()).map(|i| solved.placement(i));
    names.zip(placed).collect()
}

fn names(result: &CompileResult) -> Vec<String> {
    stand(result).into_iter().map(|(name, _)| name).collect()
}

/// What is not looked into in the last deliverable.
fn unseen(result: &CompileResult) -> String {
    let design = result.design.as_ref().expect("a design");
    let last = result.emits.last().and_then(|e| e.shape);
    let of_it = last.and_then(|root| design.unseen.get(&root));
    let all = of_it.into_iter().flatten();
    all.map(|(_, why)| why.as_str())
        .collect::<Vec<_>>()
        .join("\n")
}

const TWO: &str = "    let a = box(10mm, 10mm, 10mm);
    let b = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 10mm);
";
const GLUED: &str =
    "    glue(provide(a.top, S { d: 1mm }, at(5mm, 5mm, 10mm)), provide(b.low, S { d: 1mm }, at(5mm, 5mm, 10mm)));
";

// Value: protects=the parts of a moved group are members by their own names, each where the moves round it put it;
// fails_when=a move is left out or done twice; why_new=nothing listed a group; seam=none; no_claim=turns (the
// machines of cubes in `cli_groups.rs`)
#[test]
fn a_group_in_a_group_stands_where_its_moves_put_it() {
    let result = machine(&format!(
        "{TWO}{GLUED}    let wall = move(box(5mm, 5mm, 5mm), 0mm, 0mm, 20mm);
    glue(provide(b.top, S {{ d: 1mm }}, at(2mm, 2mm, 20mm)), provide(wall.low, S {{ d: 1mm }}, at(2mm, 2mm, 20mm)));
    let pair = move(union(a, b), 1mm, 0mm, 0mm);
    emit assembly(move(union(pair, move(wall, 1mm, 0mm, 0mm)), 0mm, 50mm, 0mm));
"
    ));
    let is: Vec<(String, [f64; 3])> = stand(&result)
        .into_iter()
        .map(|(name, at)| (name, at.expect("a place").trans))
        .collect();
    let want = [
        ("move/pair/a", [1.0, 50.0, 0.0]),
        ("move/pair/b", [1.0, 50.0, 0.0]),
        // (Its own move is a part of the shape, and the connector puts it there.)
        ("move/wall", [0.0, 50.0, 0.0]),
    ];
    assert_eq!(is.len(), want.len(), "{is:?}");
    for ((name, at), (want_name, want_at)) in is.iter().zip(want) {
        assert_eq!(name, want_name, "{is:?}");
        let near = at.iter().zip(want_at).all(|(a, b)| (a - b).abs() < 1e-9);
        assert!(near, "{is:?}");
    }
}

// Value: protects=a group inside of a group that a connector puts somewhere else is taken apart as well; fails_when=
// the source has it in its seat, and it is taken for another shape there; why_new=found by random machines; seam=
// none; no_claim=joints that move
#[test]
fn a_group_that_a_connector_seats_is_taken_apart() {
    let result = machine(&format!(
        "{TWO}{GLUED}    let c = move(box(5mm, 5mm, 5mm), 0mm, 0mm, 20mm);
    glue(provide(b.top, S {{ d: 1mm }}, at(2mm, 2mm, 20mm)), provide(c.low, S {{ d: 1mm }}, at(2mm, 2mm, 20mm)));
    let far = move(union(b, c), 40mm, 7mm, 0mm);
    emit assembly(move(union(a, far), 0mm, 50mm, 0mm));
"
    ));
    assert_eq!(names(&result), ["move/a", "move/far/b", "move/far/c"]);
    for (name, at) in stand(&result) {
        let at = at.expect("a place").trans;
        let near = at
            .iter()
            .zip([0.0, 50.0, 0.0])
            .all(|(a, b)| (a - b).abs() < 1e-9);
        assert!(near, "{name}: {at:?}");
    }
}

// Value: protects=what a group, the assembly round it and a part of it are assigned reaches the part as in a list, the
// nearest one first; fails_when=an assignment is lost with the id of the moved shape; why_new=the material is kept by
// that id; seam=none; no_claim=several deliverables
#[test]
fn a_part_of_a_group_is_made_as_its_group_is() {
    let result = machine(&format!(
        "{TWO}{GLUED}    let c = move(box(5mm, 5mm, 5mm), 50mm, 0mm, 0mm);
    let pair = union(a, b);
    let one = move(rotate(pair, 1, 0, 0, 90deg), 0mm, 0mm, 0mm);
    b.material = abs;
    one.material = petg;
    one.print_up = (0, 0, 1);
    let rig = assembly(one, c);
    rig.material = pla;
    emit rig;
"
    ));
    let design = result.design.as_ref().expect("a design");
    let root = result.emits[0].shape.expect("a shape");
    let made: Vec<_> = leaf_members(design, root)
        .into_iter()
        .map(|part| design.part_manufacturing(part))
        .collect();
    let materials: Vec<_> = made.iter().map(|m| m.material.map(|m| m.ident)).collect();
    assert_eq!(materials, [Some("petg"), Some("abs"), Some("pla")]);
    // Turned by 90° about X, the group's +Z is the part's +Y.
    let up = made[0].print_up;
    let near = up
        .iter()
        .zip([0.0, 1.0, 0.0])
        .all(|(a, b)| (a - b).abs() < 1e-9);
    assert!(near, "{up:?}");
}

// Value: protects=a connector on a group as a whole holds the part that its locator is on; fails_when=the first
// part is taken, or the connector is lost; why_new=the group is no member any more; seam=none; no_claim=what a
// kernel measures
#[test]
fn a_connector_on_the_whole_group_is_on_the_part_beside_it() {
    let on = |z: i32| {
        let result = machine(&format!(
            "{TWO}{GLUED}    let one = move(union(a, b), 0mm, 0mm, 0mm);
    let wall = move(box(5mm, 10mm, 20mm), -5mm, 0mm, 0mm);
    let side = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 0mm, 5mm, {z}mm);
    glue(provide(wall.face, S {{ d: 1mm }}, side), provide(one.side, S {{ d: 1mm }}, side));
    emit assembly(wall, one);
"
        ));
        let design = result.design.as_ref().expect("a design");
        let root = result.emits[0].shape.expect("a shape");
        let graph = build_graph_for(design, root);
        let edge = graph.edges.iter().find(|e| e.connector == 1);
        let edge = edge.expect("the connector joins two members");
        assert_eq!(edge.a, 0);
        (names(&result)[edge.b].clone(), unseen(&result))
    };
    assert_eq!(on(4), ("one/a".to_string(), String::new()));
    assert_eq!(on(16), ("one/b".to_string(), String::new()));
    // On the seam it is on both, and these are one to each other.
    assert_eq!(on(10), ("one/a".to_string(), String::new()));
}

/// Two parts with a nest between them, so that there is something to look into.
const NESTED: &str =
    "    nest(provide(a.top, S { d: 1mm }, at(5mm, 5mm, 10mm)), provide(b.low, S { d: 1mm }, at(5mm, 5mm, 10mm)));
";

// Value: protects=a group that is not taken apart is named with the reason, and one that is only glued is not;
// fails_when=it is left out without a word, or a right glued copy is undecided; why_new=the stage before copies are
// listed; seam=none; no_claim=what `datum assembly` makes of it
#[test]
fn a_group_that_stays_one_part_says_why() {
    let bolt =
        "    bolt(provide(a.t, S { d: 3mm }), provide(b.h, S { d: 3mm }), cap_screw(M3, 10));\n";
    let cases = [
        (
            NESTED,
            "emit assembly(move(union(a, b), 0mm, 0mm, 0mm));",
            "",
            2,
        ),
        (
            NESTED,
            "let p = union(a, b); emit assembly(move(p, 0mm, 0mm, 0mm), move(p, 30mm, 0mm, 0mm));",
            "more than once",
            2,
        ),
        (
            NESTED,
            "emit assembly(a, move(union(a, b), 30mm, 0mm, 0mm));",
            "more than once",
            2,
        ),
        (
            NESTED,
            "emit assembly(linear_pattern(union(a, b), 2, 40mm, datum_z()));",
            "more than once",
            1,
        ),
        (
            NESTED,
            "emit assembly(mirror(union(a, b), 1, 0, 0));",
            "it is mirrored",
            1,
        ),
        (
            bolt,
            "emit assembly(rotate(union(a, b), 1, 0, 0, 90deg));",
            "it is turned",
            1,
        ),
        (
            bolt,
            "emit assembly(move(union(a, b), 1mm, 0mm, 0mm));",
            "",
            2,
        ),
        (
            GLUED,
            "let p = union(a, b); emit assembly(move(p, 0mm, 0mm, 0mm), move(p, 30mm, 0mm, 0mm));",
            "",
            2,
        ),
        // (The bolt without a locator is between two parts beside the group.)
        (
            NESTED,
            "let c = move(box(9mm, 9mm, 5mm), 0mm, 0mm, -5mm); let d = move(box(9mm, 9mm, 5mm), 20mm, 0mm, 0mm);
             glue(provide(c.t, S { d: 1mm }, at(5mm, 5mm, 0mm)), provide(a.u, S { d: 1mm }, at(5mm, 5mm, 0mm)));
             bolt(provide(c.v, S { d: 3mm }), provide(d.h, S { d: 3mm }), cap_screw(M3, 10));
             emit assembly(c, move(union(a, b), 0mm, 0mm, 0mm), d);",
            "",
            4,
        ),
        // (The other deliverable has it twice.)
        (
            NESTED,
            "let p = move(union(a, b), 0mm, 0mm, 0mm); emit assembly(p, move(p, 30mm, 0mm, 0mm)); emit assembly(p);",
            "",
            2,
        ),
        (GLUED, "emit move(union(a, b), 1mm, 0mm, 0mm);", "", 2),
        ("", "emit move(union(a, b), 1mm, 0mm, 0mm);", "", 1),
    ];
    for (joint, emit, why, members) in cases {
        let result = machine(&format!("{TWO}{joint}    {emit}\n"));
        let said = unseen(&result);
        assert_eq!(said.is_empty(), why.is_empty(), "{emit}: {said}");
        assert!(said.contains(why), "{emit}: {said}");
        assert_eq!(names(&result).len(), members, "{emit}");
    }
}

// Value: protects=a group round copies is taken apart although each copy stays one part and is held as a whole;
// fails_when=a connector on a copy is taken for one that could mean several parts; why_new=the usual way to hold a
// copy; seam=none; no_claim=the parts of a copy
#[test]
fn a_group_round_copies_is_taken_apart() {
    let result = machine(&format!(
        "{TWO}{NESTED}    let plate = move(box(60mm, 10mm, 5mm), 0mm, 0mm, -5mm);
    let pair = union(a, b);
    let one = move(pair, 0mm, 0mm, 0mm);
    let two = move(pair, 40mm, 0mm, 0mm);
    glue(provide(plate.p, S {{ d: 1mm }}, at(5mm, 5mm, 0mm)), provide(one.low, S {{ d: 1mm }}, at(5mm, 5mm, 0mm)));
    glue(provide(plate.q, S {{ d: 1mm }}, at(45mm, 5mm, 0mm)), provide(two.low, S {{ d: 1mm }}, at(45mm, 5mm, 0mm)));
    emit assembly(move(union(plate, one, two), 0mm, 0mm, 5mm));
"
    ));
    assert_eq!(names(&result), ["move/plate", "move/one", "move/two"]);
    assert_eq!(unseen(&result).matches("more than once").count(), 2);
    let design = result.design.as_ref().expect("a design");
    let root = result.emits[0].shape.expect("a shape");
    let solved = solve(design, &build_graph_for(design, root));
    assert!(solved.disconnected.is_empty(), "{solved:?}");
}

// Value: protects=the source is still there for a command that reads it, which has to say that it did not look into
// the group; fails_when=the listed form is what every command gets; why_new=the viewer and `simulate` are not moved
// yet; seam=none; no_claim=which commands say so (`cli_groups.rs`)
#[test]
fn the_source_keeps_the_group_and_says_so() {
    let source = format!(
        "struct S {{ d: Length }}\nfn main() {{\n    process fdm;\n{TWO}    emit assembly(move(union(a, b), 1mm, 0mm, 0mm));\n}}\n"
    );
    let result = compile(&source);
    let told = result.groups_not_looked_into().expect("a warning");
    assert_eq!(told.code.as_deref(), Some("W0418"));
    assert_eq!(names(&result), ["move"]);
    let result = result.into_machine();
    assert_eq!(names(&result), ["move/a", "move/b"]);
    assert!(result.groups_not_looked_into().is_none());
}

// Value: protects=a bought part that no connector is on goes with its group, wherever that goes, and is told as
// attached to a made one; fails_when=it is loose, or stays where it was drawn; why_new=in a list it would be loose;
// seam=none; no_claim=imports
#[test]
fn a_bought_part_goes_with_its_group() {
    let result = machine(&format!(
        "{TWO}{GLUED}    let field = reference(move(box(50mm, 50mm, 5mm), 0mm, 0mm, -5mm));
    let one = move(union(field, a, b), 0mm, 0mm, 0mm);
    let wall = box(5mm, 5mm, 5mm);
    glue(provide(wall.top, S {{ d: 1mm }}, at(2mm, 2mm, 5mm)), provide(a.low, S {{ d: 1mm }}, at(2mm, 2mm, 0mm)));
    emit assembly(wall, one);
"
    ));
    let is = stand(&result);
    let field = is.iter().find(|(name, _)| name == "one/field");
    let at = field.and_then(|(_, at)| *at).expect("a place");
    // The wall is 5 mm high, and what stands on it is raised by that.
    assert_eq!(at.trans.map(|v| v.round()), [0.0, 0.0, 5.0], "{is:?}");
    let design = result.design.as_ref().expect("a design");
    let root = result.emits[0].shape.expect("a shape");
    let graph = build_graph_for(design, root);
    assert!(solve(design, &graph).disconnected.is_empty(), "{is:?}");
}

// Value: protects=many groups inside one another are neither walked for hours nor passed without a word; fails_when=
// each of them looks through the design; why_new=20,000 of them took minutes in `datum check`; seam=none; no_claim=where
// the bound is
#[test]
fn very_deep_groups_stay_one_part_and_say_so() {
    let deep = |levels: usize| {
        let mut body = format!("{TWO}{GLUED}    let g0 = union(a, b);\n");
        for i in 1..=levels {
            body += &format!("    let g{i} = move(union(g{}), 1mm, 0mm, 0mm);\n", i - 1);
        }
        machine(&format!("{body}    emit assembly(g{levels});\n"))
    };
    let few = deep(30);
    assert_eq!((names(&few).len(), unseen(&few)), (2, String::new()));
    let many = deep(3_000);
    assert_eq!(names(&many), ["g3000"]);
    assert!(
        unseen(&many).contains("inside one another"),
        "{}",
        unseen(&many)
    );
}

/// What is refused, else how each part of every deliverable is made.
type Made = Result<Vec<BTreeMap<String, String>>, BTreeSet<String>>;

fn made(source: &str) -> Made {
    let result = compile(source);
    if !result.accepted() {
        let codes = result.diagnostics.iter().filter_map(|d| d.code.clone());
        let codes: BTreeSet<String> = codes.collect();
        // (What else is wrong with a part that is made in two ways is asked of one of them.)
        let clash = codes
            .get("E0707")
            .cloned()
            .map(|clash| BTreeSet::from([clash]));
        return Err(clash.unwrap_or(codes));
    }
    let result = result.into_machine();
    let design = result.design.as_ref().expect("a design");
    let resolver = design.manufacturing_resolver();
    let roots = result.emits.iter().map(|e| e.shape.expect("a shape"));
    let of_root = |root| {
        let graph = build_graph_for(design, root);
        let names = member_display_names(design, &graph);
        let parts = graph.parts.iter().zip(names);
        parts
            .map(|(part, name)| {
                let own = name.rsplit('/').next().expect("a name").to_string();
                (own, format!("{:?}", resolver.part(part.shape)))
            })
            .collect()
    };
    Ok(roots.map(of_root).collect())
}

/// How many random machines each test tries.
fn how_many(usual: u64) -> u64 {
    let given = std::env::var("DATUM_GROUPS_RANDOM").ok();
    given.map_or(usual, |n| n.parse().expect("a number"))
}

/// The same parts in groups, each with settings that change on the way: with the groups as assemblies in the assembly,
/// and moved.
fn with_settings(seed: u64) -> [String; 2] {
    let mut state = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) + 1;
    let mut pick = |n: usize| {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (state >> 33) as usize % n
    };
    let other = pick(5);
    let named = ["p0", "p1", "p2", "p3", "p4", "g0", "g1", "rig", "other"];
    let emits = [
        &["emit rig;"][..],
        &["emit rig;", "emit other;"],
        &["emit other;", "emit rig;"],
    ];
    let mut lines: Vec<String> = emits[pick(3)].iter().map(|l| l.to_string()).collect();
    for _ in 0..pick(5) {
        let what = match pick(8) {
            0 => "process cnc_mill;".to_string(),
            1 => "process fdm;".to_string(),
            n => {
                let settings = [
                    "material = pla",
                    "material = petg",
                    "material = aluminium_6061",
                    "process = cnc_mill",
                    "process = fdm { infill: 0.5 }",
                    "print_up = (1, 0, 0)",
                ];
                format!("{}.{};", named[pick(named.len())], settings[n - 2])
            }
        };
        lines.insert(pick(lines.len() + 1), what);
    }
    [["assembly", ""], ["move(union", ", 1mm, 2mm, 3mm)"]].map(|[before, after]| {
        let mut body = "fn main() {\n    process fdm;\n".to_string();
        for i in 0..5 {
            body += &format!("    let p{i} = box({}mm, 5mm, 5mm);\n", i + 5);
        }
        body += &format!(
            "    let g0 = {before}(p0, p1){after};\n    let g1 = {before}(g0, p2){after};\n    \
             let rig = assembly(g1, p3);\n    let other = assembly(p4, p{other});\n    {}\n}}\n",
            lines.join("\n    ")
        );
        body
    })
}

// Value: protects=each part of a moved group is made as the same part of a list, whatever is assigned to it, the groups
// round it, the assembly or the design, before the `emit` and after it, and is refused for the same faults (also where
// two deliverables make it in different ways); fails_when=a group is one print for the settings, or its parts get those
// of the end of `main`; why_new=`E0499` and `E0707` were asked of the group; seam=none; no_claim=turned groups
#[test]
fn the_parts_of_a_group_are_made_as_those_of_a_list() {
    let [mut accepted, mut refused] = [0, 0];
    for seed in 0..how_many(600) {
        let [list, group] = with_settings(seed);
        let is = made(&group);
        assert_eq!(is, made(&list), "seed {seed}:\n{group}");
        *(if is.is_ok() {
            &mut accepted
        } else {
            &mut refused
        }) += 1;
    }
    assert!(accepted > 200 && refused > 60, "{accepted}, {refused}");
}

// Value: protects=a part of a group is asked for its own settings also where a connector puts another part of the group
// somewhere else first; fails_when=the group is judged by the run that has not built that part in its seat yet, where it
// looks like one that stays whole; why_new=an example was refused so (`E0804`, #556); seam=none; no_claim=the seat
#[test]
fn a_group_is_asked_when_its_parts_are_in_their_seats() {
    let source = |group: &str| {
        format!(
            "struct S {{ d: Length }}
fn at(x: Length, y: Length, z: Length) -> Solid {{ return move(cylinder(1mm, 1mm, datum_z()), x, y, z); }}
fn main() {{
    process fdm;
    let t = printed_thread(6mm, 1mm, 10mm);
    t.process = fdm;
    let b = move(box(10mm, 10mm, 10mm), 20mm, 0mm, 0mm);
    glue(provide(t.top, S {{ d: 1mm }}, at(0mm, 0mm, 10mm)), provide(b.low, S {{ d: 1mm }}, at(25mm, 5mm, 0mm)));
    let g = {group};
    g.process = cnc_mill;
    emit assembly(g);
}}
"
        )
    };
    let list = made(&source("assembly(t, b)"));
    assert!(list.is_ok(), "{list:?}");
    assert_eq!(made(&source("move(union(t, b), 1mm, 0mm, 0mm)")), list);
}
