//! A connector seats the part it names, whatever the order of the members, or the design is
//! rejected with an error that names it (`E0336`, `E0337`, `E0338`). Kernel-free: the solved
//! poses are what every build, export and check places the parts by.

use datum_core::assembly::{build_graph, build_graph_for, solve, Transform};
use datum_core::geom::member_transforms;
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_core::pipeline::{compile, CompileResult};

const HEAD: &str = "struct S { d: Length }
fn main() {
    process fdm;
";
/// A base of 30 x 30 x 10 with a seat on its top, and a lid that belongs there.
const BASE_AND_LID: &str = "    let base = box(30mm, 30mm, 10mm);
    let lid = box(30mm, 30mm, 4mm);
    glue(provide(base.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)), provide(lid.b, S { d: 1mm }, lid));
";

fn design(body: &str) -> CompileResult {
    compile(&format!("{HEAD}{body}}}\n"))
}

fn codes(r: &CompileResult) -> Vec<&str> {
    r.diagnostics
        .iter()
        .filter(|d| d.severity == datum_core::diag::Severity::Error)
        .filter_map(|d| d.code.as_deref())
        .collect()
}

/// The solved pose of every member of the accepted design, in member order (`None`: not placed,
/// so it stays where it was built).
fn poses(r: &CompileResult) -> Vec<Option<Transform>> {
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let design = r.design.as_ref().expect("an IR");
    let graph = build_graph(design);
    let solved = solve(design, &graph);
    (0..graph.len()).map(|m| solved.placement(m)).collect()
}

/// The one error of a rejected design: its code and its text.
fn error(r: &CompileResult) -> (&str, &str) {
    let mut errors = r
        .diagnostics
        .iter()
        .filter(|d| d.severity == datum_core::diag::Severity::Error);
    let e = errors.next().expect("an error");
    assert!(errors.next().is_none(), "{:?}", r.diagnostics);
    (e.code.as_deref().unwrap_or(""), &e.message)
}

const HERE: Option<Transform> = Some(Transform::IDENTITY);

fn up(z: f64) -> Option<Transform> {
    Some(Transform::translation(0.0, 0.0, z))
}

// Value: protects=the member that is the part, or is made from it, is seated wherever it stands in the assembly; fails_when=the first member with the shape in its construction takes the connector (a moved copy, a jig cut with it, a pattern of it); why_new=no test listed a copy before the part; seam=none; no_claim=does not measure a STEP file
#[test]
fn a_copy_a_jig_or_a_pattern_never_takes_the_connector_of_the_part() {
    for (others, name) in [
        ("move(lid, 40mm, 0mm, 0mm)", "a moved copy"),
        ("rotate(lid, 0, 0, 1, 90deg)", "a turned copy"),
        ("mirror(lid, 1, 0, 0)", "a mirrored copy"),
        ("linear_pattern(lid, 2, 100mm, datum_z())", "a pattern"),
        (
            "cut(move(box(60mm, 60mm, 6mm), -10mm, -10mm, -3mm), lid)",
            "a jig",
        ),
        (
            "cut(move(box(60mm, 60mm, 6mm), -10mm, -10mm, -3mm), move(lid, 0mm, 0mm, 1mm))",
            "a jig",
        ),
    ] {
        for (members, lid) in [("base, x, lid", 2), ("base, lid, x", 1)] {
            let r = design(&format!(
                "{BASE_AND_LID}    let x = {others};\n    emit assembly({members});\n"
            ));
            let at = poses(&r);
            assert_eq!(at[0], HERE, "{name}: {members}");
            assert_eq!(at[lid], up(10.0), "{name}: {members}");
            assert_eq!(at[3 - lid], None, "{name}: {members}");
        }
    }
}

// Value: protects=a part edited after its interface was provided is still that part; fails_when=only the very shape of the interface counts, or a cut tool counts like a cut body; why_new=the interface sat on the final solid in every test with a jig; seam=none; no_claim=none
#[test]
fn the_member_made_from_the_part_is_seated() {
    for made in [
        "cut(lid, move(cylinder(5mm, 20mm, datum_z()), 15mm, 15mm, -5mm))",
        "fuse(lid, move(box(6mm, 6mm, 6mm), 12mm, 12mm, 3mm))",
        "fuse(move(box(6mm, 6mm, 6mm), 12mm, 12mm, 3mm), lid)",
        "fillet(lid, 1mm)",
        "intersect(move(box(28mm, 28mm, 28mm), 1mm, 1mm, 0mm), lid)",
    ] {
        for (members, at_lid) in [("base, jig, copy, done", 3), ("base, done, copy, jig", 1)] {
            let r = design(&format!(
                "{BASE_AND_LID}    let done = {made};
    let jig = cut(move(box(60mm, 60mm, 6mm), -10mm, -10mm, -3mm), done);
    let copy = move(done, 0mm, 80mm, 0mm);
    emit assembly({members});\n"
            ));
            let at = poses(&r);
            assert_eq!(at.iter().flatten().count(), 2, "{made}: {members}");
            assert_eq!(at[at_lid], up(10.0), "{made}: {members}");
        }
    }
    // The part itself is closer than one that is made from it.
    let r = design(&format!(
        "{BASE_AND_LID}    emit assembly(base, fillet(lid, 1mm), lid);\n"
    ));
    assert_eq!(poses(&r), [HERE, None, up(10.0)]);
    // A hole's interface sits on its cutter: the plate has the hole, not the jig cut with the plate.
    let hole = "    let hole = move(cylinder(5mm, 20mm, datum_z()), 15mm, 15mm, -5mm);
    let base = box(30mm, 30mm, 10mm);
    let plate = cut(box(30mm, 30mm, 4mm), hole);
    let jig = cut(move(box(60mm, 60mm, 6mm), -10mm, -10mm, -3mm), plate);
    glue(provide(base.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 15mm, 15mm, 10mm)),
         provide(hole.b, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 15mm, 15mm, 0mm)));\n";
    let r = design(&format!("{hole}    emit assembly(base, jig, plate);\n"));
    assert_eq!(poses(&r), [HERE, None, up(10.0)]);
}

// Value: protects=a design in which only a moved copy of the interface's part is a member still works; fails_when=only the part itself counts; why_new=none pinned it beside the new rule; seam=none; no_claim=none
#[test]
fn a_moved_copy_is_seated_where_it_is_the_only_one() {
    let r = design(&format!(
        "{BASE_AND_LID}    emit assembly(base, move(lid, 40mm, 0mm, 2mm));\n"
    ));
    assert_eq!(
        poses(&r),
        [HERE, Some(Transform::translation(-40.0, 0.0, 8.0))]
    );
    // A whole group that is moved is one member, so an interface on the group seats it.
    let r = design(
        "    let base = box(30mm, 30mm, 10mm);
    let pair = union(box(4mm, 4mm, 4mm), move(box(4mm, 4mm, 4mm), 6mm, 0mm, 0mm));
    glue(provide(base.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)),
         provide(pair.b, S { d: 1mm }, box(1mm, 1mm, 1mm)));
    emit assembly(base, move(pair, 0mm, 0mm, 3mm));\n",
    );
    assert_eq!(poses(&r), [HERE, up(7.0)]);
}

// Value: protects=two members that are the part in the same way are an error naming both; fails_when=the first listed takes the connector; why_new=new code; seam=none; no_claim=none
#[test]
fn two_equal_members_are_e0336_and_both_are_named() {
    for (a, b) in [
        ("fillet(lid, 1mm)", "chamfer(lid, 1mm)"),
        ("move(lid, 40mm, 0mm, 0mm)", "move(lid, 80mm, 0mm, 0mm)"),
    ] {
        for members in ["base, eins, zwei", "zwei, base, eins"] {
            let r = design(&format!(
                "{BASE_AND_LID}    let eins = {a};\n    let zwei = {b};\n    emit assembly({members});\n"
            ));
            let (code, text) = error(&r);
            assert_eq!(code, "E0336", "{text}");
            for word in ["`b`", "`eins`", "`zwei`", "adhesive bond"] {
                assert!(text.contains(word), "{word}: {text}");
            }
        }
    }
}

/// A group of two parts, built on the ground, that a connector puts on the base.
const PAIR_ON_BASE: &str = "    let base = box(30mm, 30mm, 10mm);
    let paar = union(box(4mm, 4mm, 4mm), move(box(4mm, 4mm, 4mm), 6mm, 0mm, 0mm));
    glue(provide(base.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)),
         provide(paar.fuss, S { d: 1mm }, box(1mm, 1mm, 1mm)));\n";

// Value: protects=a connector that would move or turn a group which the assembly takes apart is an error; fails_when=the connector is dropped; why_new=new code; seam=none; no_claim=none
#[test]
fn a_connector_that_would_move_a_group_is_e0337() {
    let body = PAIR_ON_BASE;
    for emit in [
        "assembly(base, paar)",
        "assembly(paar, base)",
        "assembly(base, assembly(paar))",
        // Its moved copy does not take the connector either.
        "assembly(base, move(paar, 50mm, 0mm, 0mm), paar)",
    ] {
        let r = design(&format!("{body}    emit {emit};\n"));
        let (code, text) = error(&r);
        assert_eq!(code, "E0337", "{emit}: {text}");
        assert!(text.contains("paar`") && text.contains("`fuss`"), "{text}");
        assert!(text.contains("fuse"), "{text}");
        assert!(text.contains("10mm from its seat"), "{text}");
    }
    // In its place, but turned; and in its place beside a base that a connector takes away.
    let turned = in_its_seat(body).replace(
        "provide(paar.fuss, S { d: 1mm }, move(box(1mm, 1mm, 1mm)",
        "provide(paar.fuss, S { d: 1mm }, move(rotate(box(1mm, 1mm, 1mm), 0, 0, 1, 90deg)",
    );
    let r = design(&format!("{turned}    emit assembly(base, paar);\n"));
    let (code, text) = error(&r);
    assert_eq!(code, "E0337", "{text}");
    assert!(text.contains(", 90° from its seat"), "{text}");
    let seated = in_its_seat(body);
    let carried = "    let foot = box(30mm, 30mm, 5mm);
    glue(provide(foot.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 5mm)),
         provide(base.b, S { d: 1mm }, box(1mm, 1mm, 1mm)));\n";
    let r = design(&format!(
        "{seated}{carried}    emit assembly(foot, base, paar);\n"
    ));
    let (code, text) = error(&r);
    assert_eq!(code, "E0337", "{text}");
    assert!(text.contains("5mm from its seat"), "{text}");
    // As one body it is a part.
    let r = design(&format!("{body}    emit base;\n    emit paar;\n"));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let one = body.replace("union(", "fuse(");
    let r = design(&format!("{one}    emit assembly(base, paar);\n"));
    assert_eq!(poses(&r), [HERE, up(10.0)]);
}

/// The design of the group on the base with the group built where the connector puts it.
fn in_its_seat(body: &str) -> String {
    let built = body
        .replace("union(box(4mm, 4mm, 4mm), move(box(4mm, 4mm, 4mm), 6mm, 0mm, 0mm))",
                 "union(move(box(4mm, 4mm, 4mm), 0mm, 0mm, 10mm), move(box(4mm, 4mm, 4mm), 6mm, 0mm, 10mm))")
        .replace("provide(paar.fuss, S { d: 1mm }, box(1mm, 1mm, 1mm))",
                 "provide(paar.fuss, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm))");
    assert_ne!(built, body);
    built
}

// Value: protects=a group that was built where its connector puts it is accepted and stays there; fails_when=every connector on a group is an error; why_new=the rule for groups is new; seam=none; no_claim=the group is not held by the connector, `datum assembly` calls its parts loose
#[test]
fn a_group_that_stands_in_its_seat_is_accepted() {
    let body = in_its_seat(PAIR_ON_BASE);
    for (emit, at) in [
        ("assembly(base, paar)", vec![HERE, None, None]),
        ("assembly(base, assembly(paar))", vec![HERE, None, None]),
        ("move(union(base, paar), 50mm, 0mm, 0mm)", vec![HERE]),
    ] {
        let r = design(&format!("{body}    emit {emit};\n"));
        assert_eq!(poses(&r), at, "{emit}");
    }
    // Its parts were seated by connectors of their own, and the group's connector agrees.
    let parts = "    let eins = box(4mm, 4mm, 4mm);
    let zwei = box(4mm, 4mm, 4mm);
    let base = box(30mm, 30mm, 10mm);
    let paar = union(eins, zwei);
    glue(provide(base.e, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)), provide(eins.b, S { d: 1mm }, eins));
    glue(provide(base.z, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)), provide(zwei.b, S { d: 1mm }, zwei));
    glue(provide(base.p, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)), provide(paar.b, S { d: 1mm }, box(1mm, 1mm, 1mm)));
    emit assembly(base, paar);\n";
    assert_eq!(poses(&design(parts)), [HERE, up(10.0), up(10.0)]);
}

/// The ways a group gets into a deliverable without being its assembly.
const WRAPPED: [&str; 11] = [
    "move(union(base, lid), 50mm, 0mm, 0mm)",
    "rotate(union(base, lid), 1, 0, 0, 90deg)",
    "mirror(union(base, lid), 1, 0, 0)",
    "linear_pattern(union(base, lid), 2, 300mm, datum_z())",
    "circular_pattern(union(base, lid), 3, 300mm, datum_z())",
    "cut(union(base, lid), move(box(40mm, 40mm, 100mm), 15mm, -5mm, -5mm))",
    "intersect(union(base, lid), box(10mm, 10mm, 200mm))",
    "fuse(base, lid)",
    "fuse(union(base, lid), move(box(5mm, 5mm, 5mm), 28mm, 0mm, 0mm))",
    "cut(move(box(90mm, 90mm, 90mm), -9mm, -9mm, -9mm), union(base, lid))",
    "assembly(post, move(union(base, lid), 50mm, 0mm, 0mm))",
];

// Value: protects=in a group inside a part the parts stand in the seats of their connectors, whatever is made of the group; fails_when=only the parts of an assembly are placed, or the group is moved with one of them; why_new=it was an error before, and torn or left as built without one before that; seam=none; no_claim=none
#[test]
fn a_connector_in_a_group_that_is_no_assembly_seats_its_part() {
    let post = "    let post = move(box(5mm, 5mm, 50mm), -20mm, 0mm, 0mm);\n";
    let built = BASE_AND_LID.replace(
        "let lid = box(30mm, 30mm, 4mm);",
        "let lid = move(box(30mm, 30mm, 4mm), 0mm, 0mm, 10mm);",
    );
    for emit in WRAPPED {
        let member = emit.starts_with("assembly").then_some(1);
        let mut at = vec![STAYS, lifted(10.0)];
        if emit.contains("5mm, 5mm, 5mm") {
            at.push(STAYS);
        }
        let r = design(&format!("{BASE_AND_LID}{post}    emit {emit};\n"));
        assert_eq!(inside(&r, 0, member), at, "{emit}");
        // What was built in its seat stays exactly there.
        let r = design(&format!("{built}{post}    emit {emit};\n"));
        assert!(
            inside(&r, 0, member).iter().all(|at| *at == STAYS),
            "{emit}"
        );
        assert!(r.design.expect("an IR").seated.is_empty(), "{emit}");
        // Nothing joins the two to the part that comes first in the group.
        let other = emit.replace("base, lid", "post, base, lid");
        let r = design(&format!("{BASE_AND_LID}{post}    emit {other};\n"));
        let (code, text) = error(&r);
        assert_eq!(code, "E0338", "{other}: {text}");
        assert!(text.contains("10mm from its seat"), "{other}: {text}");
        assert!(text.contains("nothing joins either of"), "{other}: {text}");
        assert!(
            text.contains("fused, moved or cut as one"),
            "{other}: {text}"
        );
    }
    // Turned in place, it is turned back.
    let turned = BASE_AND_LID.replace(
        "let lid = box(30mm, 30mm, 4mm);",
        "let lid = move(rotate(box(30mm, 30mm, 4mm), 0, 0, 1, 90deg), 0mm, 0mm, 10mm);",
    );
    let r = design(&format!("{turned}    emit fuse(base, lid);\n"));
    let at = inside(&r, 0, None);
    let back = Transform::rotation(0.0, 0.0, 1.0, -std::f64::consts::FRAC_PI_2).expect("an axis");
    assert!(at[0] == STAYS && close(&at[1], &back), "{at:?}");
}

// Value: protects=the section view beside the assembly is checked too, and the assembly's own poses hold in both; fails_when=only connectors that join nothing in the assembly are looked at; why_new=new code; seam=none; no_claim=none
#[test]
fn a_view_beside_the_assembly_shows_the_seated_parts() {
    // The view is built from the same parts, and they are placed in it as in the assembly.
    let r = design(&format!(
        "{BASE_AND_LID}    let view = move(cut(union(base, lid), box(9mm, 9mm, 99mm)), 50mm, 0mm, 0mm);
    emit assembly(base, lid, view);\n"
    ));
    assert_eq!(poses(&r), [HERE, up(10.0), None]);
    assert_eq!(inside(&r, 0, Some(2)), [STAYS, lifted(10.0)]);
    // And from other shapes of the parts.
    let r = design(&format!(
        "{BASE_AND_LID}    let view = move(cut(union(base, fillet(lid, 1mm)), box(9mm, 9mm, 99mm)), 50mm, 0mm, 0mm);
    emit assembly(base, lid, view);\n"
    ));
    assert_eq!(poses(&r), [HERE, up(10.0), None]);
    assert_eq!(inside(&r, 0, Some(2)), [STAYS, lifted(10.0)]);
}

// Value: protects=parts joined to each other but not to the first part are an error where the connector would move one; fails_when=the solve starts at the first part only and leaves them where they were built; why_new=the loose report of `datum assembly` was the only word on it; seam=none; no_claim=they are not seated on each other
#[test]
fn parts_that_nothing_joins_to_the_first_one_are_e0338() {
    let r = design(&format!(
        "{BASE_AND_LID}    let post = move(box(5mm, 5mm, 50mm), -20mm, 0mm, 0mm);\n    emit assembly(post, base, lid);\n"
    ));
    let (code, text) = error(&r);
    assert_eq!(code, "E0338", "{text}");
    assert!(
        text.contains("nothing joins either of them to `post`"),
        "{text}"
    );
    let r = design(&format!(
        "{}    let post = move(box(5mm, 5mm, 50mm), -20mm, 0mm, 0mm);\n    emit assembly(post, base, lid);\n",
        BASE_AND_LID.replace(
            "let lid = box(30mm, 30mm, 4mm);",
            "let lid = move(box(30mm, 30mm, 4mm), 0mm, 0mm, 10mm);"
        )
    ));
    assert!(r.accepted(), "{:?}", r.diagnostics);
}

// Value: protects=a copy of a part, fused into another member, belongs where it was fused, and the connector of the part itself is followed by the assembly; fails_when=a group inside a member is asked for a connector that joins two members, or has the part only as a copy; why_new=a right design was E0338; seam=none; no_claim=none
#[test]
fn a_connector_that_the_assembly_follows_is_no_business_of_a_group_in_a_member() {
    let copy = "move(base, 28mm, 0mm, 0mm)";
    for (emit, at) in [
        (
            format!("assembly(base, fuse(lid, {copy}))"),
            vec![HERE, up(10.0)],
        ),
        (
            format!("assembly(fuse(lid, {copy}), base)"),
            vec![HERE, up(-10.0)],
        ),
        // Two copies in the one body: neither is meant.
        (
            format!("assembly(base, fuse(lid, {copy}, move(base, -28mm, 0mm, 0mm)))"),
            vec![HERE, up(10.0)],
        ),
        (
            format!("assembly(base, move(fuse(lid, {copy}), 0mm, 0mm, 3mm))"),
            vec![HERE, up(7.0)],
        ),
        (
            format!(
                "assembly(base, cut(fuse(lid, {copy}), move(box(5mm, 5mm, 50mm), 9mm, 9mm, -9mm)))"
            ),
            vec![HERE, up(10.0)],
        ),
        // A spare part beside the assembly, and in a deliverable of its own.
        (
            format!("assembly(base, lid, fuse(fillet(lid, 1mm), {copy}))"),
            vec![HERE, up(10.0), None],
        ),
        (
            format!("fuse(lid, {copy});\n    emit assembly(base, lid)"),
            vec![HERE, up(10.0)],
        ),
        // The part itself is fused to a lid that was built beside it: one body all the same.
        (
            "assembly(base, fuse(move(lid, 28mm, 0mm, 0mm), base))".into(),
            vec![HERE, Some(Transform::translation(-28.0, 0.0, 10.0))],
        ),
    ] {
        let r = design(&format!("{BASE_AND_LID}    emit {emit};\n"));
        assert_eq!(poses(&r), at, "{emit}");
    }
    // The body stays as it was fused, also where the lid by itself is seated beside it.
    for (emit, member) in [
        (format!("assembly(base, fuse(lid, {copy}))"), 1),
        (format!("assembly(base, lid, fuse(lid, {copy}))"), 2),
    ] {
        let r = design(&format!("{BASE_AND_LID}    emit {emit};\n"));
        assert_eq!(inside(&r, 0, Some(member)), [STAYS, STAYS], "{emit}");
    }
    // Where nothing else follows the connector, or a group shows the two parts themselves, it holds in
    // the group.
    let under = Transform::translation(-28.0, 0.0, -10.0);
    for (emits, at) in [
        (format!("emit fuse(lid, {copy});"), vec![STAYS, under]),
        (
            format!("emit move(union(base, fuse(lid, {copy})), 50mm, 0mm, 0mm);"),
            vec![STAYS, lifted(10.0)],
        ),
        (
            "emit fuse(base, lid); emit assembly(base, lid);".into(),
            vec![STAYS, lifted(10.0)],
        ),
    ] {
        let r = design(&format!("{BASE_AND_LID}    {emits}\n"));
        assert_eq!(inside(&r, 0, None), at, "{emits}");
    }
}

// Value: protects=a moved group is seated by the interface of the group although its parts are members too; fails_when=parts that are listed by themselves are taken for the group, and the connector does nothing; why_new=a connector was dropped without a word; seam=none; no_claim=none
#[test]
fn a_moved_group_beside_its_own_parts_is_seated() {
    let body = "    let base = box(30mm, 30mm, 10mm);
    let a = move(box(5mm, 5mm, 5mm), 0mm, 0mm, 20mm);
    let b = move(box(5mm, 5mm, 5mm), 10mm, 0mm, 20mm);
    let paar = union(a, b);
    let kopie = move(paar, 50mm, 0mm, 0mm);
    glue(provide(base.t, S { d: 1mm }, box(1mm, 1mm, 1mm)), provide(paar.fuss, S { d: 1mm }, box(1mm, 1mm, 1mm)));\n";
    let back = Some(Transform::translation(-50.0, 0.0, 0.0));
    for (emit, at) in [
        ("assembly(base, kopie, a, b)", vec![HERE, back, None, None]),
        ("assembly(base, a, b, kopie)", vec![HERE, None, None, back]),
        ("assembly(base, kopie)", vec![HERE, back]),
        // A view of the assembly beside it has the group in it, but is not what is joined.
        (
            "assembly(base, a, b, move(cut(union(base, paar), box(9mm, 2mm, 99mm)), 50mm, 0mm, 0mm))",
            vec![HERE, None, None, None],
        ),
        // The group stands in its seat, and what is only cut with it or mirrored never takes it.
        ("assembly(base, paar, kopie)", vec![HERE, None, None, None]),
        (
            "assembly(base, a, b, mirror(paar, 1, 0, 0))",
            vec![HERE, None, None, None],
        ),
        (
            "assembly(base, a, b, cut(move(box(9mm, 9mm, 9mm), 0mm, 0mm, 18mm), paar))",
            vec![HERE, None, None, None],
        ),
    ] {
        let r = design(&format!("{body}    emit {emit};\n"));
        assert_eq!(poses(&r), at, "{emit}");
    }
    // The assembly moves `b`, and the copy of the group stays as it was built.
    let moved = "    glue(provide(base.y, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 3mm)), provide(b.v, S { d: 1mm }, box(1mm, 1mm, 1mm)));";
    let r = design(&format!(
        "{body}{moved}\n    emit assembly(base, kopie, a, b);\n"
    ));
    assert_eq!(poses(&r), [HERE, back, None, up(3.0)]);
    assert_eq!(inside(&r, 0, Some(1)), [STAYS, STAYS]);
    // A connector moves `b` in the copy too: nothing says where the interface of the group is.
    let in_there = moved.replace("base.y", "a.y");
    let r = design(&format!(
        "{body}{in_there}\n    emit assembly(base, kopie);\n"
    ));
    let (code, text) = error(&r);
    assert_eq!(code, "E0364", "{text}");
    assert!(
        text.contains("`fuss`") && text.contains("cannot be told"),
        "{text}"
    );
}

// Value: protects=a body that takes only its outline, or a choice of edges, from a part is no owner of the part's connector; fails_when=an operand that gives no material counts like the body itself; why_new=the regions of fillet_in and chamfer_in did; seam=none; no_claim=pocket_to_fit and the bevel need an imported part, see cli_seating
#[test]
fn a_body_that_takes_only_the_outline_of_a_part_never_takes_its_connector() {
    for outline in [
        "insertion_channel(block, lid, block.face_top, 20mm, 0.3mm)",
        "fillet_in(block, 1mm, lid)",
        "chamfer_in(block, 1mm, lid)",
        "cut(block, lid)",
        "cut_opt(block, lid)",
    ] {
        for lid in ["lid", "fillet(lid, 1mm)", "move(lid, 0mm, 0mm, 0mm)"] {
            for (members, at) in [
                ("base, deckel, tray", [HERE, up(10.0), None]),
                ("base, tray, deckel", [HERE, None, up(10.0)]),
            ] {
                let r = design(&format!(
                    "{BASE_AND_LID}    let block = box(60mm, 40mm, 30mm);
    let tray = {outline};\n    let deckel = {lid};\n    emit assembly({members});\n"
                ));
                assert_eq!(poses(&r), at, "{outline}, {lid}: {members}");
            }
        }
    }
}

/// A body with two threaded holes that is split into two members between or along them, and the two
/// screws of the holes.
const SPLIT_BODY: &str =
    "    let bohrung = rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg);
    let loch_a = move(bohrung, 10mm, 10mm, 12mm);
    let loch_b = move(bohrung, 50mm, 10mm, 12mm);
    let ganz = cut(cut(box(60mm, 20mm, 12mm), loch_a), loch_b);
    let schnitt = move(box(60mm, 40mm, 40mm), 30mm, -10mm, -10mm);
    let links = cut(ganz, schnitt);
    let rechts = intersect(ganz, schnitt);
    let gewinde_a = printed_thread(6mm, 1mm, 5mm);
    let gewinde_b = printed_thread(6mm, 1mm, 5mm);
    let kopf = move(cylinder(10mm, 4mm, datum_z()), 0mm, 0mm, -4mm);
    let eins = fuse(kopf, gewinde_a);
    let zwei = fuse(kopf, gewinde_b);
    screw(loch_a, gewinde_a);
    screw(loch_b, gewinde_b);\n";

/// Every order of `names`.
fn orders(names: &[&'static str]) -> Vec<Vec<&'static str>> {
    match names {
        [] => vec![Vec::new()],
        _ => (0..names.len())
            .flat_map(|i| {
                let mut rest = names.to_vec();
                let first = rest.remove(i);
                orders(&rest).into_iter().map(move |mut order| {
                    order.insert(0, first);
                    order
                })
            })
            .collect(),
    }
}

// Value: protects=a hole that was cut before the body was split belongs to both halves, and where these stand as they were built the choice makes no difference; fails_when=two equal members are an error although every choice puts the screw in the same place, or none although it does not; why_new=seven right designs were E0336; seam=none; no_claim=none
#[test]
fn the_halves_of_a_split_body_are_as_good_as_each_other_where_they_stand_together() {
    let fuge = "    glue(provide(links.f, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)),
        provide(rechts.f, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)));\n";
    let mut seen: Option<[Transform; 2]> = None;
    for order in orders(&["links", "rechts", "eins", "zwei"]) {
        let r = design(&format!(
            "{SPLIT_BODY}{fuge}    emit assembly({});\n",
            order.join(", ")
        ));
        let at = poses(&r);
        let of = |name: &str| {
            let m = order.iter().position(|o| *o == name).expect("a member");
            at[m].unwrap_or_else(|| panic!("{order:?}: {name} is not placed"))
        };
        let body = of("links").inverse();
        assert!(close(&of("links"), &of("rechts")), "{order:?}");
        let screws = ["eins", "zwei"].map(|s| body.compose(&of(s)));
        let first = seen.get_or_insert(screws);
        assert!(
            first.iter().zip(&screws).all(|(a, b)| close(a, b)),
            "{order:?}"
        );
        // The holes are 40 mm apart, and so are the screws.
        let [a, b] = screws.map(|s| s.trans);
        assert!(
            (b[0] - a[0] - 40.0).abs() < 1e-6 && (b[1] - a[1]).abs() < 1e-6,
            "{a:?}, {b:?}"
        );
    }
    // One half is taken 5 mm away by another connector, or can turn against the other one.
    let foot = "    let fuss = move(box(9mm, 9mm, 9mm), 0mm, 90mm, 0mm);
    glue(provide(links.f, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)),
        provide(fuss.l, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 90mm, 0mm)));
    glue(provide(rechts.f, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)),
        provide(fuss.r, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 5mm, 90mm, 0mm)));\n";
    let hinge = "    let fuss = move(box(9mm, 9mm, 9mm), 30mm, 0mm, -9mm);
    glue(provide(links.f, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)),
        provide(fuss.l, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)));
    pivot(provide(rechts.f, S { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 30mm, 0mm, 0mm)),
        provide(fuss.r, S { d: 1.4mm }, move(cylinder(1mm, 1mm, datum_z()), 30mm, 0mm, 0mm)));\n";
    // Or nothing joins the halves at all.
    let nothing = "    let fuss = move(box(9mm, 9mm, 9mm), 0mm, 90mm, 0mm);\n";
    for joint in [foot, hinge, nothing] {
        for order in orders(&["links", "rechts", "eins", "zwei"]) {
            let r = design(&format!(
                "{SPLIT_BODY}{joint}    emit assembly({}, fuss);\n",
                order.join(", ")
            ));
            let codes = codes(&r);
            assert!(codes.contains(&"E0336"), "{order:?}: {:?}", r.diagnostics);
        }
    }
    // Two holes of the whole body are joined to each other: both halves have both of them.
    let pair = "    glue(provide(ganz.p, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)),
        provide(ganz.q, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 35mm, 0mm, 0mm)));\n";
    let r = design(&format!(
        "{SPLIT_BODY}{fuge}{pair}    emit assembly(links, rechts, eins, zwei);\n"
    ));
    assert_eq!(error(&r).0, "E0336");
    let r = design(&format!(
        "{SPLIT_BODY}{fuge}{}    emit assembly(links, rechts, eins, zwei);\n",
        pair.replace("35mm", "30mm")
    ));
    assert!(r.accepted(), "{:?}", r.diagnostics);
}

/// xorshift64*: the same designs on every run.
struct Random(u64);

impl Random {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 33) as usize) % n
    }
    fn chance(&mut self, one_in: usize) -> bool {
        self.below(one_in) == 0
    }
    fn at(&mut self) -> [f64; 3] {
        [(); 3].map(|()| self.below(160) as f64 / 2.0 - 40.0)
    }
}

/// A pose of the random designs: turned about Z by quarters, then moved.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Place {
    quarters: usize,
    at: [f64; 3],
}

impl Place {
    fn transform(self) -> Transform {
        let turn = self.quarters as f64 * std::f64::consts::FRAC_PI_2;
        let turned = Transform::rotation(0.0, 0.0, 1.0, turn).unwrap_or(Transform::IDENTITY);
        let [x, y, z] = self.at;
        Transform::translation(x, y, z).compose(&turned)
    }
    fn source(self, solid: &str) -> String {
        let [x, y, z] = self.at;
        let turn = self.quarters * 90;
        format!("move(rotate({solid}, 0, 0, 1, {turn}deg), {x:?}mm, {y:?}mm, {z:?}mm)")
    }
}

/// The offset of the same point and axes seen from `frame`.
fn seen_from(frame: &Transform, world: &Transform) -> Place {
    let t = frame.inverse().compose(world);
    let quarters = (t.rot[1][0].atan2(t.rot[0][0]) / std::f64::consts::FRAC_PI_2).round();
    Place {
        quarters: quarters.rem_euclid(4.0) as usize,
        at: t.trans.map(|v| (v * 2.0).round() / 2.0),
    }
}

fn close(a: &Transform, b: &Transform) -> bool {
    let d = a.inverse().compose(b);
    d.rot_is_identity_within(1e-9) && d.trans.iter().all(|v| v.abs() < 1e-6)
}

fn shuffled(r: &mut Random, n: usize) -> Vec<usize> {
    let mut order: Vec<usize> = (0..n).collect();
    for i in (1..n).rev() {
        order.swap(i, r.below(i + 1));
    }
    order
}

/// Machines of boxes with a KNOWN right place: every part has a place in the finished machine and
/// another one where it is built, the connectors are written from those two, and copies, jigs and
/// patterns of the parts stand between them in any order. A part can be a moved group whose own
/// parts are members too, it can be fused with a moved copy of another one, and it can be split into
/// two members that are joined where they were built, or not at all. A design is right
/// when all parts of the machine stand to each other as in the finished one and nothing else has
/// moved; it may be rejected only where the rule says so.
// Value: protects=no order of the members and no copy, jig or pattern among them puts a part anywhere but where its connectors say; fails_when=the order decides which member is seated, or a dropped connector goes unnoticed; why_new=every other test has a design somebody thought of; seam=none; no_claim=glue only, boxes only
#[test]
fn random_machines_are_seated_right_in_every_order_or_rejected() {
    let mut r = Random(0x5ea7);
    let (mut seated, mut rejected) = (0, 0);
    let (mut fused, mut groups, mut torn, mut split) = (0, 0, 0, 0);
    for case in 0..160 {
        let n = 2 + r.below(4);
        let in_place = r.chance(4);
        let finished: Vec<Place> = (0..n)
            .map(|_| Place {
                quarters: r.below(4),
                at: r.at(),
            })
            .collect();
        let built: Vec<Place> = (0..n)
            .map(|i| match in_place {
                true => finished[i],
                false => Place {
                    quarters: r.below(4),
                    at: r.at(),
                },
            })
            .collect();
        let mut src = String::new();
        let mut extras: Vec<String> = Vec::new();
        // How the interface's shape goes into the member: it is the member, the member is cut
        // from it or fused with it, or it is moved into place.
        let mut only_moved = vec![false; n];
        // The parts of a group that is moved into place, where they are parts of the machine.
        let mut group_of: Vec<Option<[usize; 2]>> = vec![None; n];
        for i in 0..n {
            let mut solid = |least: usize| {
                let size = [(); 3].map(|()| least + r.below(20));
                format!("box({}mm, {}mm, {}mm)", size[0], size[1], size[2])
            };
            let raw = solid(4);
            let loose = [solid(3), solid(3)];
            let there = built[i].source(&format!("roh{i}"));
            let mut rough = raw;
            let (part, member) = match r.below(6) {
                0 => (there, format!("teil{i}")),
                1 => (
                    there,
                    format!("cut(teil{i}, {})", built[i].source("box(2mm, 2mm, 2mm)")),
                ),
                2 => (
                    there,
                    format!("fuse({}, teil{i})", built[i].source("box(3mm, 3mm, 30mm)")),
                ),
                kind => {
                    only_moved[i] = true;
                    if kind == 4 && i >= 2 {
                        let a = r.below(i);
                        let b = (a + 1 + r.below(i - 1)) % i;
                        group_of[i] = Some([a, b]);
                        rough = format!("union(m{a}, m{b})");
                    } else if kind >= 4 {
                        for (name, solid) in ["a", "b"].into_iter().zip(&loose) {
                            let at = r.at();
                            let [x, y, z] = at;
                            src += &format!(
                                "    let lose{i}{name} = move({solid}, {x:?}mm, {y:?}mm, {z:?}mm);\n"
                            );
                            extras.push(format!("lose{i}{name}"));
                        }
                        rough = format!("union(lose{i}a, lose{i}b)");
                        groups += 1;
                    }
                    (format!("roh{i}"), built[i].source(&format!("teil{i}")))
                }
            };
            src += &format!(
                "    let roh{i} = {rough};\n    let teil{i} = {part};\n    let m{i} = {member};\n"
            );
        }
        let mut joined_to = vec![None];
        for i in 1..n {
            let j = r.below(i);
            joined_to.push(Some(j));
            let world = Place {
                quarters: r.below(4),
                at: r.at(),
            }
            .transform();
            let sides: Vec<String> = [j, i]
                .into_iter()
                .map(|k| {
                    // Where the finished machine has this point of the part, in the part's own
                    // coordinates: those of its box when the interface is on the box.
                    let own = finished[k].transform();
                    let on_box = seen_from(&own, &world);
                    let at = match only_moved[k] {
                        true => on_box,
                        false => seen_from(
                            &Transform::IDENTITY,
                            &built[k].transform().compose(&on_box.transform()),
                        ),
                    };
                    let marker = at.source("box(1mm, 1mm, 1mm)");
                    format!("provide(teil{k}.f{i}, S {{ d: 1mm }}, {marker})")
                })
                .collect();
            src += &format!("    glue({}, {});\n", sides[0], sides[1]);
        }
        let mut members: Vec<String> = (0..n).map(|i| format!("m{i}")).collect();
        // Two members hold a part in the same way.
        let mut equal = group_of.iter().flatten().flatten().any(|&k| only_moved[k]);
        // Some are fused with a moved copy of another part.
        let mut is_fused = vec![false; n];
        // Some are split into two members, the second of which has this number.
        let mut half: Vec<Option<usize>> = vec![None; n];
        let mut is_joined = vec![true; n];
        for i in 0..n {
            if r.chance(6) {
                half[i] = Some(members.len());
                is_joined[i] = !r.chance(3);
                let region = built[i].source("move(box(9mm, 9mm, 99mm), -4mm, -4mm, -4mm)");
                src += &format!(
                    "    let h{i} = cut(m{i}, {region});\n    let g{i} = intersect(m{i}, {region});\n"
                );
                if is_joined[i] {
                    let at = "move(box(1mm, 1mm, 1mm), 7mm, 7mm, 7mm)";
                    src += &format!("    glue(provide(h{i}.g, S {{ d: 1mm }}, {at}), provide(g{i}.h, S {{ d: 1mm }}, {at}));\n");
                }
                members[i] = format!("h{i}");
                members.push(format!("g{i}"));
                split += 1;
            } else if r.chance(5) {
                let j = (i + 1 + r.below(n - 1)) % n;
                // (Not one that has this part in it: two places of it in one member are E0364.)
                let (mut inside, mut has_it) = (vec![j], false);
                while let Some(k) = inside.pop() {
                    has_it |= k == i;
                    inside.extend(group_of[k].into_iter().flatten());
                }
                if has_it {
                    continue;
                }
                equal |= only_moved[j];
                let copy = Place {
                    quarters: r.below(4),
                    at: r.at(),
                }
                .source(&format!("m{j}"));
                src += &format!("    let f{i} = fuse(m{i}, {copy});\n");
                members[i] = format!("f{i}");
                is_fused[i] = true;
                fused += 1;
            }
        }
        for x in 0..r.below(4) {
            let i = r.below(n);
            let extra = match r.below(7) {
                0 => {
                    equal |= only_moved[i];
                    Place {
                        quarters: r.below(4),
                        at: r.at(),
                    }
                    .source(&format!("m{i}"))
                }
                1 => format!("cut(move(box(90mm, 90mm, 90mm), -45mm, -45mm, -45mm), m{i})"),
                2 => format!("linear_pattern(m{i}, 2, 200mm, datum_z())"),
                3 => format!("mirror(m{i}, 1, 0, 0)"),
                // These have only its outline.
                4 => {
                    src += &format!("    let block{x} = box(90mm, 90mm, 90mm);\n");
                    format!("insertion_channel(block{x}, m{i}, block{x}.face_top, 20mm, 0.3mm)")
                }
                5 => format!("fillet_in(box(90mm, 90mm, 90mm), 1mm, m{i})"),
                _ => format!("chamfer_in(box(90mm, 90mm, 90mm), 1mm, m{i})"),
            };
            src += &format!("    let x{x} = {extra};\n");
            extras.push(format!("x{x}"));
        }
        members.append(&mut extras);
        // The part of the machine that a member is, or is a half of.
        let part_of = |m: usize| match half.iter().position(|h| *h == Some(m)) {
            Some(i) => Some(i),
            None => Some(m).filter(|&m| m < n),
        };
        for _ in 0..3 {
            let order = shuffled(&mut r, members.len());
            let mut list: Vec<String> = order.iter().map(|&m| members[m].clone()).collect();
            // Now and then some of them as a group of their own, which changes nothing.
            if r.chance(3) {
                let from = r.below(list.len());
                let some: Vec<String> = list.drain(from..).collect();
                list.push(format!("union({})", some.join(", ")));
            }
            // A group that is no assembly now and then.
            let wrap = r.chance(5);
            let emit = match wrap {
                true => format!("move(union({}), 7mm, 0mm, 0mm)", list.join(", ")),
                false => format!("assembly({})", list.join(", ")),
            };
            let full = format!("{src}    emit {emit};\n");
            let d = design(&full);
            let ground = part_of(order[0]);
            // Nothing holds the halves of a part together: only one could go where the machine wants it.
            let unclear = equal || (!in_place && is_joined.contains(&false));
            let mut expected = Vec::new();
            if unclear {
                expected.push("E0336");
            }
            // Two joined parts of the machine as a group that is moved into place: in there one of them is
            // seated on the other, so the interface on the group has no place.
            let joined = |&[a, b]: &[usize; 2]| joined_to[a] == Some(b) || joined_to[b] == Some(a);
            if !in_place && group_of.iter().flatten().any(joined) {
                expected.push("E0364");
                torn += 1;
            }
            if !in_place && ground.is_none() {
                expected.push("E0338");
            }
            let got = codes(&d);
            if !expected.is_empty() {
                // Without a connector that could mean two parts, or has no place, others hang in the air.
                let known = |c: &&str| {
                    expected.contains(c)
                        || (unclear && ["E0337", "E0338", "E0364", "E0365"].contains(c))
                        || (expected[0] == "E0364" && *c == "E0338")
                };
                let all = unclear || expected.iter().all(|c| got.contains(c));
                assert!(
                    all && got.contains(&expected[0]) && got.iter().all(known),
                    "case {case}: {expected:?}, not {got:?}\n{full}"
                );
                rejected += 1;
                continue;
            }
            assert!(d.accepted(), "case {case}: {:?}\n{full}", d.diagnostics);
            let at = match wrap {
                true => inside(&d, 0, None).into_iter().map(Some).collect(),
                false => poses(&d),
            };
            let mut machine: Option<Transform> = None;
            for (pose, &m) in at.iter().zip(&order) {
                let pose = pose.unwrap_or(Transform::IDENTITY);
                let Some(m) = part_of(m) else {
                    assert_eq!(pose, Transform::IDENTITY, "case {case}\n{full}");
                    continue;
                };
                // The motion that takes the finished machine to where this part stands now is the
                // same for all parts.
                let moved = pose
                    .compose(&built[m].transform())
                    .compose(&finished[m].transform().inverse());
                let machine = *machine.get_or_insert(moved);
                assert!(
                    close(&machine, &moved),
                    "case {case}: m{m} is not seated\n{full}"
                );
            }
            seated += 1;
        }
    }
    assert!(
        seated > 100 && rejected > 50 && fused > 40 && groups > 40 && torn > 5 && split > 40,
        "{seated} seated, {rejected} rejected, {fused} fused, {groups} groups, {torn} torn, {split} split"
    );
}

/// Where the parts of the outermost group in the `emit`-th deliverable stand (in its member `member`, if it
/// is an assembly), in the order they are written.
fn inside(r: &CompileResult, emit: usize, member: Option<usize>) -> Vec<Transform> {
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let design = r.design.as_ref().expect("an IR");
    let root = r.emits[emit].shape.expect("a solid");
    let mut open = vec![match member {
        Some(m) => design.shapes[root.0].inputs[m],
        None => root,
    }];
    while let Some(shape) = open.pop() {
        let shape = &design.shapes[shape.0];
        if matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse) {
            return parts_in(design, root, shape.id);
        }
        open.extend(shape.inputs.iter().rev());
    }
    panic!("no group");
}

fn parts_in(design: &Design, root: ShapeId, group: ShapeId) -> Vec<Transform> {
    let inputs = &design.shapes[group.0].inputs;
    let at = member_transforms(design, root, group);
    let part = |(&input, at): (&ShapeId, Transform)| match design.shapes[input.0].kind {
        ShapeKind::Union => parts_in(design, root, input),
        _ => vec![at],
    };
    inputs.iter().zip(at).flat_map(part).collect()
}

const STAYS: Transform = Transform::IDENTITY;

fn lifted(z: f64) -> Transform {
    Transform::translation(0.0, 0.0, z)
}

const FOOT: &str = "    let foot = move(box(30mm, 30mm, 5mm), 0mm, 60mm, 0mm);
    glue(provide(foot.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 60mm, 5mm)),
         provide(base.u, S { d: 1mm }, box(1mm, 1mm, 1mm)));\n";

// Value: protects=a body fused from a part and something else stays one body where it was built, whatever the assembly does with that part (#320); fails_when=the places of the assembly's members are taken for the same shapes inside a part; why_new=one body became two in the STEP, and datum said OK; seam=none; no_claim=the STEP itself, which cli_seating.rs measures
#[test]
fn a_fused_body_is_not_torn_by_the_assembly_that_moves_one_of_its_parts() {
    let arm = "move(box(5mm, 5mm, 30mm), 28mm, 0mm, 0mm)";
    for (member, at) in [
        (format!("fuse(base, {arm})"), vec![STAYS, STAYS]),
        (format!("fuse({arm}, base)"), vec![STAYS, STAYS]),
        (
            format!("move(fuse(base, {arm}), 90mm, 0mm, 0mm)"),
            vec![STAYS, STAYS],
        ),
        // The lid goes on the base in there as well, and the arm is where it was built.
        (
            format!("fuse(base, lid, {arm})"),
            vec![STAYS, lifted(10.0), STAYS],
        ),
        (
            format!("cut(union(lid, base), {arm})"),
            vec![STAYS, lifted(-10.0)],
        ),
        (format!("fuse(union({arm}, base), union(lid))"), vec![]),
    ] {
        let last = design(&format!(
            "{BASE_AND_LID}{FOOT}    emit assembly(foot, base, lid, {member});\n"
        ));
        if at.is_empty() {
            // Nothing joins the lid and the base to the arm, which comes first.
            let (code, text) = error(&last);
            assert_eq!(code, "E0338", "{member}");
            assert!(text.contains("fused, moved or cut as one group"), "{text}");
            continue;
        }
        assert_eq!(inside(&last, 0, Some(3)), at, "{member}");
        let there = Transform::translation(0.0, 60.0, 5.0);
        let lid = Transform::translation(0.0, 60.0, 15.0);
        assert_eq!(
            poses(&last),
            [HERE, Some(there), Some(lid), None],
            "{member}"
        );
        // Emitted by itself, before or after the assembly.
        for emits in [
            format!("emit {member}; emit assembly(foot, base, lid);"),
            format!("emit assembly(foot, base, lid); emit {member};"),
        ] {
            let r = design(&format!("{BASE_AND_LID}{FOOT}    {emits}\n"));
            let nth = usize::from(!emits.starts_with("emit assembly"));
            assert_eq!(inside(&r, 1 - nth, None), at, "{emits}");
        }
    }
}

// Value: protects=a section view shows the parts in the seats of their connectors, beside the assembly in either order and without one (#323); fails_when=only the assembly emitted last places the parts of a group; why_new=the view was right or wrong by the order of the `emit` lines, then an error; seam=none; no_claim=none
#[test]
fn a_section_view_has_the_parts_in_their_seats_whatever_is_emitted_beside_it() {
    let source = "    let a = box(10mm, 9mm, 4mm);
    let b = box(6mm, 8mm, 4mm);
    let marker = box(1mm, 1mm, 1mm);
    glue(provide(a.head, S { d: 1mm }, move(marker, 8mm, 0mm, 0mm)), provide(b.tail, S { d: 1mm }, marker));
    let cutter = move(cylinder(2mm, 4mm, datum_z()), 3mm, 3mm, 0mm);
    let machine = union(a, b);\n";
    let at = [STAYS, Transform::translation(8.0, 0.0, 0.0)];
    for (emits, view, whole) in [
        (
            "emit cut(union(a, b), cutter); emit assembly(a, b);",
            0,
            Some(1),
        ),
        (
            "emit assembly(a, b); emit cut(union(a, b), cutter);",
            1,
            Some(0),
        ),
        ("emit cut(union(a, b), cutter);", 0, None),
        ("emit machine; emit cut(machine, cutter);", 1, Some(0)),
        ("emit cut(machine, cutter); emit machine;", 0, Some(1)),
    ] {
        let r = design(&format!("{source}    {emits}\n"));
        assert_eq!(inside(&r, view, None), at, "{emits}");
        if let Some(whole) = whole {
            assert_eq!(inside(&r, whole, None), at, "{emits}");
        }
    }
}

// Value: protects=a part on top of a part that a connector moves inside a fused body stands on it where it is now, over any depth of such bodies; fails_when=the interface is carried into the member as if nothing in there had moved; why_new=nothing in a member moved before, that was an error; seam=none; no_claim=none
#[test]
fn a_part_is_seated_on_what_a_connector_has_moved_inside_a_body() {
    let cap = "    let cap = move(box(9mm, 9mm, 2mm), 0mm, 40mm, 0mm);
    glue(provide(lid.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 4mm)),
         provide(cap.b, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 40mm, 0mm)));\n";
    let on_top = Transform::translation(0.0, -40.0, 14.0);
    for (body, at) in [
        ("fuse(base, lid)", on_top),
        ("cut(union(base, lid), box(3mm, 3mm, 3mm))", on_top),
        (
            "move(union(base, lid), 5mm, 0mm, 0mm)",
            Transform::translation(5.0, -40.0, 14.0),
        ),
    ] {
        let r = design(&format!(
            "{BASE_AND_LID}{cap}    emit assembly({body}, cap);\n"
        ));
        assert_eq!(poses(&r), [HERE, Some(at)], "{body}");
        // The body with the cap on it, again inside another one.
        let r = design(&format!(
            "{BASE_AND_LID}{cap}    let body = {body};\n    emit fuse(body, cap);\n"
        ));
        assert_eq!(inside(&r, 0, None), [STAYS, at], "{body}");
    }
}

// Value: protects=a part made from another one and a moved or mirrored copy of it is seated by the part itself (#321); fails_when=every way to the interface's shape counts alike, also the one that was moved, mirrored or only cut with; why_new=a right design was E0364; seam=none; no_claim=none
#[test]
fn the_part_itself_is_seated_and_not_a_copy_that_it_was_made_with() {
    for lid in [
        "cut(lid, move(lid, 0mm, 0mm, 1mm))",
        "cut(lid, move(lid, 0mm, 0mm, 1mm));\n    let done = fillet(done, 1mm)",
        "fuse(move(lid, 0mm, 20mm, 2mm), lid)",
        "fuse(lid, mirror(lid, 1, 0, 0))",
        "fuse(lid, move(cut(lid, box(5mm, 5mm, 5mm)), 20mm, 0mm, 0mm))",
        "cut(lid, linear_pattern(lid, 2, 3mm, datum_z()))",
    ] {
        let r = design(&format!(
            "{BASE_AND_LID}    let done = {lid};\n    emit assembly(base, done);\n"
        ));
        assert_eq!(poses(&r), [HERE, up(10.0)], "{lid}");
    }
    // What was moved as a whole goes along.
    let r = design(&format!(
        "{BASE_AND_LID}    emit assembly(base, move(cut(lid, move(lid, 0mm, 0mm, 1mm)), 0mm, 0mm, 3mm));\n"
    ));
    assert_eq!(poses(&r), [HERE, up(7.0)]);
    // Neither of two moved copies is the part.
    for lid in [
        "fuse(move(lid, 0mm, 20mm, 0mm), move(lid, 0mm, 0mm, 1mm))",
        "cut(move(union(lid, move(lid, 9mm, 0mm, 0mm)), 1mm, 0mm, 0mm), box(5mm, 5mm, 5mm));\n    let done = fuse(done, move(lid, 0mm, 0mm, 1mm))",
        "linear_pattern(lid, 2, 30mm, datum_z())",
        "mirror(lid, 1, 0, 0)",
    ] {
        let r = design(&format!(
            "{BASE_AND_LID}    let done = {lid};\n    emit assembly(base, done);\n"
        ));
        let (code, text) = error(&r);
        assert_eq!(code, "E0364", "{lid}: {text}");
    }
}

// Value: protects=a connector whose two interfaces are on one part is an error that names the part (#311); fails_when=the connector is counted and does nothing; why_new=new code; seam=none; no_claim=none
#[test]
fn a_connector_that_joins_a_part_to_itself_is_e0339() {
    let parts = "    let base = box(30mm, 30mm, 10mm);
    let lid = move(box(30mm, 30mm, 4mm), 0mm, 0mm, 40mm);
    glue(provide(base.oben, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)), provide(base.unten, S { d: 1mm }, box(1mm, 1mm, 1mm)));\n";
    for (emit, part) in [
        ("assembly(base, lid)", "`base`"),
        ("assembly(lid, fillet(base, 1mm))", "`fillet`"),
        ("assembly(lid, base); emit base", "`base`"),
        ("fuse(base, lid)", "the one part"),
        ("base", "the one part"),
    ] {
        let r = design(&format!("{parts}    emit {emit};\n"));
        let (code, text) = error(&r);
        assert_eq!(code, "E0339", "{emit}: {text}");
        for word in [part, "`oben`", "`unten`", "the other part"] {
            assert!(text.contains(word), "{emit}: {text}");
        }
    }
    // Two parts that are one body somewhere are joined in there, or in the other deliverable.
    let two = parts.replace("base.unten", "lid.unten").replace(
        "move(box(30mm, 30mm, 4mm), 0mm, 0mm, 40mm)",
        "box(30mm, 30mm, 4mm)",
    );
    for emit in [
        "fuse(base, lid)",
        "assembly(box(5mm, 5mm, 5mm), cut(fuse(base, lid), box(5mm, 5mm, 5mm)))",
        "fuse(base, lid); emit assembly(base, lid)",
    ] {
        let r = design(&format!("{two}    emit {emit};\n"));
        assert!(r.accepted(), "{emit}: {:?}", r.diagnostics);
    }
}

/// Machines of boxes with a known right place, as an assembly, and beside it groups of some of the parts
/// inside other parts (a fused body, a section view, a moved group), as members of the assembly or emitted
/// by themselves, in any order. In each group the first part stays, those that are connected to it over
/// parts of the group stand to it as in the finished machine, and all others stay as they were built.
// Value: protects=a group inside a part is placed by its own connectors and by nothing else, in every order and wrapping; fails_when=the assembly, another group or the order of the `emit` lines reaches into it, or one part of it is forgotten; why_new=new rule; seam=none; no_claim=glue only, boxes only, no copies (the other random test has these)
#[test]
fn random_groups_inside_parts_stand_by_their_own_connectors() {
    let mut r = Random(0x320_323);
    let (mut seated, mut as_built, mut rejected, mut alone) = (0, 0, 0, 0);
    for case in 0..250 {
        let n = 2 + r.below(5);
        let mut place = || Place {
            quarters: r.below(4),
            at: r.at(),
        };
        let finished: Vec<Place> = (0..n).map(|_| place()).collect();
        let built: Vec<Place> = (0..n).map(|_| place()).collect();
        let mut src = String::new();
        for (i, at) in built.iter().enumerate() {
            let there = at.source("box(9mm, 8mm, 7mm)");
            let member = match r.below(3) {
                0 => format!("teil{i}"),
                1 => format!("cut(teil{i}, {})", at.source("box(2mm, 2mm, 2mm)")),
                _ => format!("fuse({}, teil{i})", at.source("box(3mm, 3mm, 30mm)")),
            };
            src += &format!("    let teil{i} = {there};\n    let m{i} = {member};\n");
        }
        let mut joined_to = vec![None];
        for i in 1..n {
            let j = r.below(i);
            joined_to.push(Some(j));
            let world = Place {
                quarters: r.below(4),
                at: r.at(),
            }
            .transform();
            let [a, b] = [j, i].map(|k| {
                // The point of the finished machine on the part as it is built.
                let on_part = finished[k].transform().inverse().compose(&world);
                let marker = seen_from(
                    &Transform::IDENTITY,
                    &built[k].transform().compose(&on_part),
                );
                let marker = marker.source("box(1mm, 1mm, 1mm)");
                format!("provide(m{k}.f{i}, S {{ d: 1mm }}, {marker})")
            });
            src += &format!("    glue({a}, {b});\n");
        }
        // The pose of each part of a group, or `None` where a connector would move one that nothing places.
        let in_group = |order: &[usize]| -> Option<Vec<Transform>> {
            let mut of: Vec<usize> = (0..n).collect();
            for _ in 0..n {
                for &i in order {
                    if let Some(j) = joined_to[i].filter(|j| order.contains(j)) {
                        let least = of[i].min(of[j]);
                        (of[i], of[j]) = (least, least);
                    }
                }
            }
            let first = order[0];
            let to = built[first]
                .transform()
                .compose(&finished[first].transform().inverse());
            let of = &of;
            let hangs =
                |&i: &usize| of[i] != of[first] && order.iter().any(|&k| k != i && of[k] == of[i]);
            let pose = |&i: &usize| match of[i] == of[first] {
                true => to
                    .compose(&finished[i].transform())
                    .compose(&built[i].transform().inverse()),
                false => STAYS,
            };
            (!order.iter().any(hangs)).then(|| order.iter().map(pose).collect())
        };
        let mut groups = Vec::new();
        for g in 0..1 + r.below(3) {
            let mut order = shuffled(&mut r, n);
            order.truncate(2 + r.below(n - 1));
            let mut names: Vec<String> = order.iter().map(|i| format!("m{i}")).collect();
            if order.len() > 2 && r.chance(3) {
                let pair = names.split_off(names.len() - 2);
                names.push(format!("union({})", pair.join(", ")));
            }
            let names = names.join(", ");
            let big = "move(box(300mm, 300mm, 300mm), -150mm, -150mm, 5mm)";
            let part = match r.below(6) {
                0 => format!("fuse({names})"),
                1 => format!("cut(fuse({names}), {big})"),
                2 => format!("cut(union({names}), {big})"),
                3 => format!("cut({big}, union({names}))"),
                4 => format!("fillet(move(fuse({names}), 7mm, 0mm, 0mm), 1mm)"),
                _ => format!("move(rotate(union({names}), 1, 0, 0, 90deg), 7mm, 0mm, 0mm)"),
            };
            src += &format!("    let g{g} = {part};\n");
            groups.push((order, r.chance(3)));
        }
        // The machine, with some of the groups as members, and the others before and after it.
        let machine = shuffled(&mut r, n);
        let mut members: Vec<(String, Option<usize>)> =
            machine.iter().map(|i| (format!("m{i}"), None)).collect();
        for (g, _) in groups.iter().enumerate().filter(|(_, (_, alone))| !alone) {
            // (Never the first one: nothing joins the machine to it.)
            let at = 1 + r.below(members.len());
            members.insert(at, (format!("g{g}"), Some(g)));
        }
        let names: Vec<&str> = members.iter().map(|(name, _)| name.as_str()).collect();
        let mut emits = vec![(format!("emit assembly({});", names.join(", ")), None)];
        for (g, _) in groups.iter().enumerate().filter(|(_, (_, alone))| *alone) {
            let at = r.below(emits.len() + 1);
            emits.insert(at, (format!("emit g{g};"), Some(g)));
            alone += 1;
        }
        let lines: Vec<&str> = emits.iter().map(|(line, _)| line.as_str()).collect();
        let full = format!("{src}    {}\n", lines.join("\n    "));
        let d = design(&full);
        let wanted: Option<Vec<_>> = groups.iter().map(|(order, _)| in_group(order)).collect();
        let Some(wanted) = wanted else {
            assert!(
                !codes(&d).is_empty() && codes(&d).iter().all(|c| *c == "E0338"),
                "case {case}: {:?}\n{full}",
                d.diagnostics
            );
            rejected += 1;
            continue;
        };
        assert!(d.accepted(), "case {case}: {:?}\n{full}", d.diagnostics);
        let whole = emits
            .iter()
            .position(|(_, g)| g.is_none())
            .expect("the machine");
        for (g, wanted) in wanted.iter().enumerate() {
            let got = match emits.iter().position(|(_, x)| *x == Some(g)) {
                Some(emit) => inside(&d, emit, None),
                None => inside(&d, whole, members.iter().position(|(_, x)| *x == Some(g))),
            };
            let same = got.iter().zip(wanted).all(|(a, b)| close(a, b));
            assert!(
                same && got.len() == wanted.len(),
                "case {case}: g{g}: {got:?}, not {wanted:?}\n{full}"
            );
            match wanted.iter().all(|at| *at == STAYS) {
                true => as_built += 1,
                false => seated += 1,
            }
        }
        // The machine itself is as if there were no groups.
        let design = d.design.as_ref().expect("an IR");
        let graph = build_graph_for(design, d.emits[whole].shape.expect("a solid"));
        let solved = solve(design, &graph);
        let machine_at = in_group(&machine).expect("every part is joined");
        let mut machine_at = machine_at.iter();
        for (m, (name, group)) in members.iter().enumerate() {
            let at = solved.placement(m);
            let right = match group {
                Some(_) => at.is_none(),
                None => close(&at.expect("placed"), machine_at.next().expect("a part")),
            };
            assert!(right, "case {case}: {name}: {at:?}\n{full}");
        }
    }
    assert!(
        seated > 200 && as_built > 4 && rejected > 15 && alone > 60,
        "{seated} seated, {as_built} as built, {rejected} rejected, {alone} alone"
    );
}

/// Where each box of the solid stands that a deliverable is, by its height: only what the design itself says
/// (its moves), which is what the kernel builds.
fn boxes_of(r: &CompileResult, emit: usize) -> Vec<(f64, Transform)> {
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let design = r.design.as_ref().expect("an IR");
    let mut open = vec![(r.emits[emit].shape.expect("a solid"), STAYS)];
    let mut boxes = Vec::new();
    while let Some((shape, at)) = open.pop() {
        let shape = &design.shapes[shape.0];
        let moved = match &shape.kind {
            ShapeKind::Box { dz, .. } => {
                boxes.push((dz.value, at));
                STAYS
            }
            ShapeKind::Translate { dx, dy, dz } => {
                Transform::translation(dx.value, dy.value, dz.value)
            }
            ShapeKind::Rotate { ax, ay, az, angle } => {
                Transform::rotation(ax.value, ay.value, az.value, angle.value).expect("an axis")
            }
            _ => STAYS,
        };
        let inputs = match shape.kind {
            ShapeKind::Cut => &shape.inputs[..1],
            _ => &shape.inputs,
        };
        open.extend(inputs.iter().map(|&input| (input, at.compose(&moved))));
    }
    boxes.sort_by(|a, b| a.0.total_cmp(&b.0));
    boxes
}

/// `n` groups inside one another, each with one more part on the one before it; the second part is glued 10 mm up.
fn tower(n: usize) -> String {
    let marker = "box(1mm, 1mm, 1mm)";
    let mut src = "    let a0 = box(10mm, 10mm, 10mm);\n    let g0 = a0;\n".to_string();
    for i in 1..=n {
        let (below, seat) = (i - 1, if i == 1 { 10 } else { 0 });
        src += &format!(
            "    let a{i} = box(10mm, 10mm, {}mm);
    glue(provide(a{below}.t{i}, S {{ d: 1mm }}, move({marker}, 0mm, 0mm, {seat}mm)), provide(a{i}.b, S {{ d: 1mm }}, {marker}));
    let g{i} = fuse(g{below}, a{i});\n",
            10 + i
        );
    }
    src
}

// Value: protects=a part is seated in a group however deep that is inside others, and one that is too deep is an error of its own; fails_when=the number of evaluations has a bound that a design reaches in silence, or that is told as a connector nothing follows; why_new=the 17th group was E0338; seam=eval::settled; no_claim=none
#[test]
fn groups_inside_groups_are_seated_to_any_depth_that_is_built() {
    for depth in [1, 16, 17, 60, 128] {
        let r = design(&format!("{}    emit g{depth};\n", tower(depth)));
        for (height, at) in boxes_of(&r, 0) {
            let up = if height == 10.0 { 0.0 } else { 10.0 };
            assert_eq!(at, lifted(up), "{depth}: the box of {height} mm");
        }
    }
    let src = format!("{}    emit g129;\n", tower(129));
    let r = design(&src);
    let (code, text) = error(&r);
    assert_eq!(code, "E0335", "{text}");
    // It is told of the group in which a part is still off its seat.
    let at = r.diagnostics.iter().find(|d| d.code.is_some());
    let at = at.expect("the error").span;
    let told = &format!("{HEAD}{src}}}\n")[at.start..at.end];
    assert!(told.starts_with("fuse(g1"), "{told}");
}

// Value: protects=whoever evaluates a program without the pipeline gets the parts in their seats, too; fails_when=one of the ways into the evaluator runs it once; why_new=`evaluate` left the lid in the base and said nothing; seam=eval::evaluate_with; no_claim=none
#[test]
fn every_way_into_the_evaluator_seats_the_parts() {
    let src = format!(
        "{HEAD}{BASE_AND_LID}    emit stack(width: 5mm, body: move(union(base, lid), 50mm, 0mm, 0mm));\n}}
fn stack(width: Length, body: Part) -> Part {{ return cut(body, box(width, 1mm, 1mm)); }}\n"
    );
    let program = compile(&src).program;
    let overrides = [("width".to_string(), datum_core::units::Quantity::mm(7.0))];
    for r in [
        datum_core::eval::evaluate(&program),
        datum_core::eval::evaluate_with_overrides(&program, &overrides.into()),
    ] {
        assert!(r.diagnostics.is_empty(), "{:?}", r.diagnostics);
        let design = &r.design;
        let root = r.emits[0].shape.expect("a solid");
        let cut = &design.shapes[root.0];
        let group = design.shapes[cut.inputs[0].0].inputs[0];
        assert_eq!(parts_in(design, root, group), [STAYS, lifted(10.0)]);
    }
}

/// A part of the random designs with groups inside groups, or one of those groups.
enum Node {
    Part(usize),
    Group { wrap: usize, of: Vec<Node> },
}

/// The ways to make one part of a group. The last one is none: a `union` in another group is a list of its parts.
const WRAPS: [&str; 6] = [
    "fuse(OF)",
    "cut(union(OF), box(1mm, 1mm, 1mm))",
    "cut(fuse(OF), box(1mm, 1mm, 1mm))",
    "move(rotate(union(OF), 0, 0, 1, 90deg), 7mm, -3mm, 11mm)",
    "move(rotate(fuse(OF), 0, 0, 1, 90deg), 7mm, -3mm, 11mm)",
    "union(OF)",
];

impl Node {
    /// What it is among the parts of another group: itself, or the parts of a `union`.
    fn members(&self) -> Vec<&Node> {
        match self {
            Node::Group { wrap: 5, of } => of.iter().flat_map(Node::members).collect(),
            _ => vec![self],
        }
    }

    /// The parts in it with where each stands in it. `right` is where a part belongs, from where it was built, and
    /// `None` for one that no connector joins to anything.
    fn places(&self, right: &[Option<Transform>]) -> Vec<(usize, Transform)> {
        let (wrap, of) = match self {
            Node::Part(i) => return vec![(*i, STAYS)],
            Node::Group { wrap, of } => (*wrap, of),
        };
        let members = of.iter().flat_map(Node::members);
        let members: Vec<_> = members.map(|member| member.places(right)).collect();
        // Where the finished machine stands, as a member has it that a connector joins to something.
        let machine = |member: &[(usize, Transform)]| {
            let mut joined = member.iter();
            joined.find_map(|&(i, at)| Some(at.compose(&right[i]?.inverse())))
        };
        let first = machine(&members[0]);
        let wrapped = Place {
            quarters: usize::from(matches!(wrap, 3 | 4)),
            at: match wrap {
                3 | 4 => [7.0, -3.0, 11.0],
                _ => [0.0; 3],
            },
        };
        let mut all = Vec::new();
        for member in members {
            let seat = first.zip(machine(&member));
            let seat = seat.map_or(STAYS, |(first, own)| first.compose(&own.inverse()));
            let seat = wrapped.transform().compose(&seat);
            all.extend(member.iter().map(|(i, at)| (*i, seat.compose(at))));
        }
        all
    }
}

/// Machines of boxes with a known right place, built up over 3 to 6 groups inside one another, each with one or two
/// more parts than the one in it, in any order and wrapping; some parts are joined to nothing. Every one of these
/// groups is emitted. In each the first part stays, those that are joined to it stand to it as in the finished
/// machine, and the others are where they were built.
// Value: protects=the seats of the inner groups are what the outer ones are seated by, over several depths; fails_when=a run takes a seat from before an inner group was built, or forgets one that it had; why_new=the other random test has one depth; seam=none; no_claim=glue only, boxes only, no group with parts that nothing places (E0338, in the other test)
#[test]
fn random_groups_inside_groups_stand_by_their_own_connectors() {
    let mut r = Random(0x0335);
    let mut moved = 0;
    for case in 0..150 {
        let depth = 3 + r.below(4);
        let mut src = String::new();
        // For each part where it is built, and where it belongs from there.
        let (mut built, mut right): (Vec<Transform>, Vec<Option<Transform>>) = Default::default();
        let mut inner: Option<(String, Node)> = None;
        let mut wanted = Vec::new();
        for level in 0..depth {
            let mut names = Vec::new();
            let more = 1 + r.below(2) + usize::from(level == 0);
            for i in built.len()..built.len() + more {
                let place = Place {
                    quarters: r.below(4),
                    at: r.at(),
                };
                src += &format!(
                    "    let m{i} = {};\n",
                    place.source(&format!("box(9mm, 8mm, {}mm)", 10 + i))
                );
                built.push(place.transform());
                let others: Vec<usize> = (0..i).filter(|&j| right[j].is_some()).collect();
                let is_alone = i > 0 && r.chance(5);
                let finished = Place {
                    quarters: r.below(4),
                    at: r.at(),
                };
                let there = finished.transform().compose(&built[i].inverse());
                right.push((!is_alone).then_some(there));
                if !is_alone && i > 0 {
                    let j = others[r.below(others.len())];
                    let world = Place {
                        quarters: r.below(4),
                        at: r.at(),
                    };
                    let [a, b] = [j, i].map(|k| {
                        let back = right[k].expect("joined").inverse();
                        let marker = seen_from(&STAYS, &back.compose(&world.transform()));
                        let marker = marker.source("box(1mm, 1mm, 1mm)");
                        format!("provide(m{k}.f{i}, S {{ d: 1mm }}, {marker})")
                    });
                    src += &format!("    glue({a}, {b});\n");
                }
                names.push((format!("m{i}"), Node::Part(i)));
            }
            names.extend(inner.take());
            let order = shuffled(&mut r, names.len());
            let mut names: Vec<Option<(String, Node)>> = names.into_iter().map(Some).collect();
            let mut names: Vec<(String, Node)> =
                order.iter().filter_map(|&k| names[k].take()).collect();
            // (Nothing is joined to a part that is joined to nothing.)
            let holds =
                |(_, node): &(String, Node)| !matches!(node, Node::Part(i) if right[*i].is_none());
            let first = names.iter().position(holds).expect("one is joined");
            names.swap(0, first);
            let wrap = r.below(WRAPS.len() - usize::from(level + 1 == depth));
            let (names, of): (Vec<String>, Vec<Node>) = names.into_iter().unzip();
            let made = WRAPS[wrap].replace("OF", &names.join(", "));
            src += &format!("    let g{level} = {made};\n");
            let node = Node::Group { wrap, of };
            if wrap != 5 {
                src += &format!("    emit g{level};\n");
                wanted.push(node.places(&right));
            }
            inner = Some((format!("g{level}"), node));
        }
        let d = design(&src);
        assert!(d.accepted(), "case {case}: {:?}\n{src}", d.diagnostics);
        assert_eq!(d.emits.len(), wanted.len(), "case {case}");
        for (emit, mut wanted) in wanted.into_iter().enumerate() {
            wanted.sort_by_key(|(i, _)| *i);
            let got = boxes_of(&d, emit);
            assert_eq!(got.len(), wanted.len(), "case {case}: {emit}\n{src}");
            for ((_, got), (i, seat)) in got.iter().zip(wanted) {
                let at = seat.compose(&built[i]);
                assert!(
                    close(got, &at),
                    "case {case}: m{i} in {emit}: {got:?}, not {at:?}\n{src}"
                );
                moved += usize::from(seat != STAYS);
            }
        }
    }
    assert!(moved > 1500, "{moved}");
}

// Value: protects=the evaluator works on any stack: what `let` puts one inside another is as deep as the design is long; fails_when=a walk through groups calls itself for each union in a union (the leaf members, or the parts that are put into their seats); why_new=the bound of 128 nested groups came after such a walk, which ran out of the 2 MiB of a worker thread; seam=assembly::taken_apart, Design::seat; no_claim=how long a check or a build of it takes
#[test]
fn a_hundred_thousand_unions_in_a_row_need_no_deep_stack() {
    let mut src =
        format!("{HEAD}{BASE_AND_LID}    let u0 = box(1mm, 1mm, 1mm);\n    let u1 = lid;\n");
    // (Each is made of the last two, since a name that was bound long ago takes long to look up.)
    for i in 2..100_002 {
        src += &format!("    let u{i} = union(u{}, u{});\n", i - 2, i - 1);
    }
    src += "    emit fuse(base, u100001);\n}\n";
    let parsed = datum_core::parser::parse(datum_core::lexer::lex(&src).tokens, src.len());
    assert!(parsed.errors.is_empty(), "{:?}", parsed.errors);
    let small = std::thread::Builder::new().stack_size(2 << 20);
    let evaluated = move || {
        let r = datum_core::eval::evaluate_with_fuel(&parsed.program, 10_000_000);
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        // The lid is moved onto the base in all of the unions, and the parts have stayed in their order.
        let made = &r.design.shapes[r.emits[0].shape.expect("a part").0];
        assert_eq!(made.kind, ShapeKind::Fuse);
        let parts = datum_core::assembly::parts_of(&r.design, &made.inputs);
        let kinds = parts.iter().map(|part| &r.design.shapes[part.0].kind);
        let size = |kind: &ShapeKind| match kind {
            ShapeKind::Box { dx, .. } => dx.value,
            ShapeKind::Translate { dz, .. } => dz.value,
            other => panic!("{other:?}"),
        };
        assert_eq!(kinds.map(size).collect::<Vec<_>>(), [30.0, 10.0, 1.0]);
    };
    let done = small.spawn(evaluated).expect("a thread").join();
    done.expect("it was evaluated");
}

// Value: protects=the place the machine stands in (a group) stays that beside a glued group inside a part and a section view of both, which shows the group with its parts in their seats; fails_when=the seats make the field no member of the assembly or no place, or the view shows the body as built; why_new=`place` and the groups inside parts were built apart; seam=none; no_claim=no insertion order
#[test]
fn a_placed_field_a_group_in_a_body_and_a_section_view_of_both() {
    let r = design(&format!(
        "{BASE_AND_LID}    let body = fuse(union(base, lid), move(box(5mm, 5mm, 5mm), 28mm, 0mm, 0mm));
    let near = reference(move(box(90mm, 5mm, 1mm), 0mm, -20mm, 0mm));
    let field = union(near, reference(move(box(90mm, 5mm, 1mm), 0mm, -30mm, 0mm)));
    let machine = union(body, field);
    place(field);
    emit machine;
    emit cut(machine, move(box(9mm, 99mm, 99mm), 15mm, -40mm, -9mm));\n"
    ));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let design = r.design.as_ref().expect("an IR");
    let roots = [0, 1].map(|e| r.emits[e].shape.expect("a solid"));
    let graph = build_graph_for(design, roots[0]);
    let placed: Vec<bool> = graph
        .parts
        .iter()
        .map(|p| design.is_place(p.shape))
        .collect();
    assert_eq!(placed, [false, true, true]);
    for root in roots {
        let machine = match design.shapes[root.0].kind {
            ShapeKind::Cut => design.shapes[root.0].inputs[0],
            _ => root,
        };
        let body = design.shapes[machine.0].inputs[0];
        assert_eq!(design.shapes[body.0].kind, ShapeKind::Fuse);
        let at = parts_in(design, root, body);
        assert_eq!(at, [STAYS, lifted(10.0), STAYS]);
    }
}

/// A pair of a base and a lid, the lid built away from its seat (`P`), bolted together (`Q`).
const GLUED: &str = "    let pair = union(base, lid);\n";
const BOLTED: &str = "    let base = box(30mm, 30mm, 12mm);
    let lid = box(30mm, 30mm, 5mm);
    bolt(provide(base.thread, S { d: 3mm }, move(cylinder(3mm, 1mm, datum_z()), 15mm, 15mm, 12mm)),
         provide(lid.hole, S { d: 3mm }, move(cylinder(3mm, 1mm, datum_z()), 15mm, 15mm, 0mm)),
         cap_screw(M3, 10));
    let pair = union(base, lid);\n";

// Value: protects=placed copies of a pair that a connector joins are accepted and are not held to each other; fails_when=the copies make the connector ambiguous, or it joins one copy to another; why_new=no test listed two copies of a group with a connector; seam=none; no_claim=does not build the solids
#[test]
fn a_connector_holds_inside_each_placed_copy_of_its_pair() {
    let turned =
        "move(rotate(pair, 0, 0, 1, 90deg), 100mm, 0mm, 0mm), rotate(pair, 1, 0, 0, 90deg)";
    let two = "    let two = union(move(pair, 50mm, 0mm, 0mm), move(pair, 90mm, 0mm, 0mm));\n";
    for (start, members, count) in [
        (
            format!("{BASE_AND_LID}{GLUED}"),
            "move(pair, 50mm, 0mm, 0mm), move(pair, 90mm, 0mm, 0mm)",
            2,
        ),
        (
            format!("{BASE_AND_LID}{GLUED}"),
            "move(pair, 50mm, 0mm, 0mm), move(pair, 90mm, 0mm, 0mm), move(pair, 130mm, 0mm, 0mm)",
            3,
        ),
        (format!("{BASE_AND_LID}{GLUED}"), turned, 2),
        (BOLTED.to_string(), turned, 2),
        (
            format!("{BASE_AND_LID}{GLUED}{two}"),
            "move(two, 0mm, 50mm, 0mm), move(two, 0mm, 100mm, 0mm)",
            2,
        ),
        (format!("{BASE_AND_LID}{GLUED}{two}"), "two", 2),
    ] {
        let r = design(&format!("{start}    emit assembly({members});\n"));
        let at = poses(&r);
        assert_eq!(at.len(), count, "{members}");
        assert!(at[1..].iter().all(Option::is_none), "{members}: {at:?}");
    }
    // A connector between the copies holds them.
    let r = design(&format!(
        "{BASE_AND_LID}{GLUED}    let a = move(pair, 50mm, 0mm, 0mm);
    let b = move(pair, 90mm, 0mm, 0mm);
    glue(provide(a.r, S {{ d: 1mm }}, move(box(1mm, 1mm, 1mm), 80mm, 0mm, 0mm)),
         provide(b.l, S {{ d: 1mm }}, move(box(1mm, 1mm, 1mm), 80mm, 0mm, 0mm)));
    emit assembly(a, b);\n"
    ));
    assert_eq!(poses(&r), [HERE, HERE]);
}

// Value: protects=E0336 stays where one of two members would have to be chosen; fails_when=equal sets of members are enough without a group in each that joins the two parts, or a jig counts as holding them; why_new=pins the limits of the rule above; seam=none; no_claim=none
#[test]
fn copies_without_both_parts_still_do_not_say_which_one_is_seated() {
    let block = "move(box(60mm, 60mm, 30mm), -10mm, -10mm, -3mm)";
    for members in [
        "move(pair, 50mm, 0mm, 0mm), move(pair, 90mm, 0mm, 0mm), move(lid, 0mm, 90mm, 0mm)"
            .to_string(),
        "move(pair, 50mm, 0mm, 0mm), move(pair, 90mm, 0mm, 0mm), move(base, 0mm, 90mm, 0mm)"
            .to_string(),
        format!(
            "move(cut({block}, pair), 100mm, 0mm, 0mm), move(cut({block}, pair), 200mm, 0mm, 0mm)"
        ),
    ] {
        let r = design(&format!(
            "{BASE_AND_LID}{GLUED}    emit assembly({members});\n"
        ));
        assert!(
            codes(&r).contains(&"E0336"),
            "{members}: {:?}",
            r.diagnostics
        );
    }
    // The pair that is there once is its two parts, and the bond is on these: the copy of one of them is loose.
    for copy in ["lid", "intersect(base, lid)"] {
        let copy = format!("move({copy}, 90mm, 0mm, 0mm)");
        for pair in ["base, lid", "move(pair, 50mm, 0mm, 0mm)"] {
            let source = format!("{BASE_AND_LID}{GLUED}    emit assembly({pair}, {copy});\n");
            let r = design(&source).into_machine();
            assert!(r.accepted(), "{source}: {:?}", r.diagnostics);
            let design = r.design.as_ref().expect("an IR");
            let graph = build_graph(design);
            let solved = solve(design, &graph);
            assert_eq!(solved.disconnected, [2], "{source}");
        }
    }
}

// Value: protects=the bill of materials has the screw of every placed copy; fails_when=a connector is counted once although each copy of its pair has it; why_new=no test counted hardware of copies; seam=none; no_claim=does not count copies that a pattern makes
#[test]
fn every_placed_copy_of_a_bolted_pair_has_its_screw_in_the_bill_of_materials() {
    let copies = "move(pair, 50mm, 0mm, 0mm), move(pair, 90mm, 0mm, 0mm)";
    let two = format!("    let two = union({copies});\n");
    for (more, emits, screws) in [
        ("", format!("emit assembly({copies});"), 2),
        (
            "",
            format!("emit assembly({copies}, move(pair, 0mm, 50mm, 0mm));"),
            3,
        ),
        (
            "",
            format!("emit assembly(base, lid); emit assembly({copies});"),
            2,
        ),
        (
            two.as_str(),
            "emit assembly(move(two, 0mm, 50mm, 0mm), move(two, 0mm, 100mm, 0mm));".to_string(),
            4,
        ),
    ] {
        let r = design(&format!("{BOLTED}{more}    {emits}\n"));
        assert!(r.accepted(), "{emits}: {:?}", r.diagnostics);
        let design = r.design.as_ref().expect("an IR");
        let bom = datum_core::bom::Bom::of_emits(design, &r.emits);
        assert_eq!(bom.total_qty(), screws, "{emits}");
    }
}

// Value: protects=copies whose parts stand differently to each other stay E0336; fails_when=equal member sets and a joining group in each are enough, so that the lid of one copy stays off its seat unsaid; why_new=every accepted case had one group, copied; seam=none; no_claim=none
#[test]
fn copies_whose_parts_stand_differently_do_not_hold_inside_each() {
    for lid in [
        "move(lid, 40mm, 0mm, 0mm)",
        "move(rotate(move(lid, -15mm, -15mm, 0mm), 0, 0, 1, 90deg), 15mm, 15mm, 0mm)",
    ] {
        for members in [
            "move(first, 50mm, 0mm, 0mm), move(second, 150mm, 0mm, 0mm)",
            "move(second, 50mm, 0mm, 0mm), move(first, 150mm, 0mm, 0mm)",
        ] {
            let r = design(&format!(
                "{BASE_AND_LID}    let first = union(base, lid);
    let second = union(base, {lid});
    emit assembly({members});\n"
            ));
            assert_eq!(
                codes(&r),
                ["E0336"],
                "{lid}: {members}: {:?}",
                r.diagnostics
            );
        }
    }
    // Two groups that are written apart and stand alike: the same parts, or copies of parts that
    // were built in their seat.
    let seated = "    let base = box(30mm, 30mm, 10mm);
    let lid = move(box(30mm, 30mm, 4mm), 0mm, 0mm, 10mm);
    glue(provide(base.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)),
         provide(lid.b, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)));\n";
    for (start, second) in [
        (BASE_AND_LID, "union(base, lid)"),
        (
            seated,
            "union(move(base, 0mm, 70mm, 0mm), move(lid, 0mm, 70mm, 0mm))",
        ),
        (
            seated,
            "union(rotate(base, 0, 0, 1, 90deg), rotate(lid, 0, 0, 1, 90deg))",
        ),
    ] {
        let r = design(&format!(
            "{start}    let first = union(base, lid);
    let second = {second};
    emit assembly(move(first, 50mm, 0mm, 0mm), move(second, 150mm, 0mm, 0mm));\n"
        ));
        assert!(r.accepted(), "{second}: {:?}", r.diagnostics);
    }
}

// Value: protects=hardware and bonds of placed copies are as many as the assembly has members with them; fails_when=a bound group reached through two unions is counted once per path, or the path count overflows or walks every path; why_new=every counted copy was reached one way; seam=none; no_claim=does not time `datum assembly` on such unions
#[test]
fn a_copy_reached_along_two_unions_is_counted_once() {
    let copies = "    let a = move(pair, 50mm, 0mm, 0mm);
    let b = move(pair, 90mm, 0mm, 0mm);
    let c = move(pair, 130mm, 0mm, 0mm);\n";
    let stack = "    let p = box(30mm, 30mm, 10mm);
    let q = box(30mm, 30mm, 4mm);
    let r = box(30mm, 30mm, 4mm);
    glue(provide(p.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)), provide(q.b, S { d: 1mm }, q));
    glue(provide(q.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 4mm)), provide(r.b, S { d: 1mm }, r));
    let pair = union(p, q, r);\n";
    let mut deep = String::from("    let u0 = union(a, b);\n    let u1 = union(u0, a);\n");
    for i in 2..93 {
        deep += &format!("    let u{i} = union(u{}, u{});\n", i - 1, i - 2);
    }
    let glued = format!("{BASE_AND_LID}{GLUED}{copies}");
    let shared = "emit assembly(union(a, b), union(a, c));";
    for (start, emit, screws, bonds) in [
        (glued, shared.to_string(), 0, 3),
        (format!("{BOLTED}{copies}"), shared.to_string(), 3, 0),
        (
            format!("{stack}{copies}{deep}"),
            "emit assembly(u92);".to_string(),
            0,
            4,
        ),
        (
            format!("{stack}{copies}{deep}"),
            "emit assembly(move(u92, 0mm, 50mm, 0mm), move(u92, 0mm, 100mm, 0mm));".to_string(),
            0,
            8,
        ),
    ] {
        let r = design(&format!("{start}    {emit}\n"));
        assert!(r.accepted(), "{emit}: {:?}", r.diagnostics);
        let design = r.design.as_ref().expect("an IR");
        let bom = datum_core::bom::Bom::of_emits(design, &r.emits);
        assert_eq!(
            (bom.total_qty(), bom.adhesive_joints),
            (screws, bonds),
            "{emit}"
        );
    }
}

/// (screws and other bought parts, bonds) that the bill of materials has for the accepted design.
fn billed(body: &str) -> (usize, usize) {
    let r = design(body);
    assert!(r.accepted(), "{body}: {:?}", r.diagnostics);
    let design = r.design.as_ref().expect("an IR");
    let bom = datum_core::bom::Bom::of_emits(design, &r.emits);
    (bom.total_qty(), bom.adhesive_joints)
}

// Value: protects=each place with both parts joined has its hardware in the bill once, for patterns, mirrors and the pair beside its copies; fails_when=a connector is counted once, a pattern does not multiply, or the pair and its copy share one count; why_new=#435 and #440, earlier copy tests had no pattern and no pair beside its copy; seam=none; no_claim=none
#[test]
fn patterns_mirrors_and_a_pair_beside_its_copy_have_their_hardware() {
    let row = "linear_pattern(pair, 2, 100mm, datum_z())";
    let ring = "circular_pattern(pair, 6, 90mm, datum_z())";
    let both = "pair, move(pair, 50mm, 0mm, 0mm)";
    for (members, places) in [
        (both.to_string(), 2),
        (row.to_string(), 2),
        (ring.to_string(), 6),
        (format!("circular_pattern({row}, 3, 300mm, datum_z())"), 6),
        (format!("{row}, move({ring}, 0mm, 500mm, 0mm)"), 8),
        (
            "pair, mirror(move(pair, 50mm, 0mm, 0mm), 1, 0, 0)".to_string(),
            2,
        ),
        (format!("{both}, move(union({both}), 0mm, 90mm, 0mm)"), 4),
        ("union(pair), pair".to_string(), 1),
        (
            "base, lid, union(move(base, 50mm, 0mm, 0mm), move(lid, 50mm, 0mm, 12mm))".to_string(),
            2,
        ),
    ] {
        let emit = format!("    emit assembly({members});\n");
        assert_eq!(billed(&format!("{BOLTED}{emit}")), (places, 0), "{members}");
    }
}

// Value: protects=washer, nut, adhesive and a panel mount's nut are counted at every place, as the screw is; fails_when=only the screw is multiplied; why_new=no copy test had other hardware than a screw or a bond; seam=none; no_claim=none
#[test]
fn every_piece_of_hardware_is_counted_at_every_place() {
    let stack = BOLTED.replace(
        "cap_screw(M3, 10)",
        "cap_screw(M3, 25), plain_washer(M3), hex_nut(M3)",
    );
    let emit = "    emit assembly(pair, linear_pattern(move(pair, 50mm, 0mm, 0mm), 3, 100mm, datum_z()));\n";
    assert_eq!(billed(&format!("{stack}{emit}")), (12, 0));
    assert_eq!(billed(&format!("{BASE_AND_LID}{GLUED}{emit}")), (0, 4));
}

// Value: protects=a copy with only one of the parts, or with loose parts, adds no hardware; fails_when=any copy of a side counts; why_new=pins the limit of the count; seam=none; no_claim=none
#[test]
fn a_copy_without_the_joint_adds_no_hardware() {
    for members in [
        "pair, move(lid, 50mm, 0mm, 0mm)",
        "pair, linear_pattern(base, 4, 100mm, datum_z())",
        "base, lid, union(move(base, 50mm, 0mm, 0mm), move(lid, 90mm, 0mm, 0mm))",
    ] {
        let r = design(&format!("{BOLTED}    emit assembly({members});\n"));
        let design = r.design.as_ref().expect("an IR");
        let bom = datum_core::bom::Bom::of_emits(design, &r.emits);
        assert_eq!(bom.total_qty(), 1, "{members}");
    }
}

// Value: protects=a panel mount's norm nut is counted once per mount and per copy; fails_when=it stays a loose part that counts once however often it is installed; why_new=no test had a copied or shared panel nut; seam=none; no_claim=does not check that the nut fits
#[test]
fn a_panel_nut_is_counted_at_every_mount() {
    let start = "struct P { d: Length, t: Length }
fn main() {
    process fdm;
    let n = hex_nut(M8);
    let p = box(60mm, 30mm, 4mm);
    let q = box(10mm, 10mm, 10mm);
    let r = box(10mm, 10mm, 12mm);
    panel_mount(provide(p.one, P { d: 8mm, t: 2mm }, move(box(1mm, 1mm, 1mm), 15mm, 15mm, 4mm)),
                provide(q.flange, P { d: 8mm, t: 2mm }, q), n);
    panel_mount(provide(p.two, P { d: 8mm, t: 2mm }, move(box(1mm, 1mm, 1mm), 45mm, 15mm, 4mm)),
                provide(r.flange, P { d: 8mm, t: 2mm }, r), n);\n";
    for (members, nuts) in [
        ("p, q, r", 2),
        ("p, q, r, move(union(p, q, r), 0mm, 50mm, 0mm)", 4),
    ] {
        let r = compile(&format!("{start}    emit assembly({members});\n}}\n"));
        assert!(r.accepted(), "{members}: {:?}", r.diagnostics);
        let bom = datum_core::bom::Bom::of_emits(r.design.as_ref().expect("an IR"), &r.emits);
        assert_eq!(bom.total_qty(), nuts, "{members}");
    }
}

// Value: protects=a place is counted once however it is reached and also when its two parts were moved there one by one; a mirrored part far from its mate adds none; fails_when=only the joints of groups are counted, or one place is counted for each path; why_new=five designs of a second reader that #435's tests had not; seam=none; no_claim=none
#[test]
fn places_are_counted_in_the_finished_machine() {
    let chain = "intersect(intersect(pair, union(pair)), union(intersect(pair, union(pair))))";
    for (members, places) in [
        (
            "base, lid, move(base, 50mm, 0mm, 0mm), move(lid, 50mm, 0mm, 12mm)",
            2,
        ),
        (
            "base, lid, union(mirror(base, 1, 0, 0), move(lid, 90mm, 0mm, 12mm))",
            1,
        ),
        ("pair, linear_pattern(pair, 2, 100mm, datum_z())", 2),
        ("pair, move(pair, 0mm, 0mm, 0mm)", 1),
        (
            "base, lid, mirror(base, 1, 0, 0), mirror(move(lid, 0mm, 0mm, 12mm), 1, 0, 0)",
            2,
        ),
        ("intersect(pair, union(pair))", 1),
        (chain, 1),
    ] {
        let emit = format!("    emit assembly({members});\n");
        assert_eq!(billed(&format!("{BOLTED}{emit}")), (places, 0), "{members}");
    }
}

// Value: protects=more places than can be followed are an error, not a number; fails_when=a count saturates or is printed; why_new=nested patterns gave 18446744073709551615 screws; seam=none; no_claim=the number up to which a list is still made
#[test]
fn too_many_places_are_an_error_not_a_number() {
    let mut body = String::from(BOLTED);
    let mut last = "pair".to_string();
    for (i, spacing) in [100, 1_000_000, 10_000_000].into_iter().enumerate() {
        body += &format!("    let p{i} = linear_pattern({last}, 10000, {spacing}mm, datum_z());\n");
        last = format!("p{i}");
    }
    let r = design(&format!("{body}    emit assembly({last});\n"));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let bom = datum_core::bom::Bom::of_emits(r.design.as_ref().expect("an IR"), &r.emits);
    assert_eq!(bom.error().and_then(|e| e.code).as_deref(), Some("E0359"));

    let many = "    let row = linear_pattern(pair, 100, 100mm, datum_z());
    emit assembly(linear_pattern(row, 1000, 100000mm, datum_z()));\n";
    assert_eq!(billed(&format!("{BOLTED}{many}")), (100_000, 0));
}

/// A base and a cap with one compression spring between them, returned as `assembly(base, cap)`.
const SPRUNG: &str = include_str!("../../../examples/compression_spring.datum");

/// The bill's quantity of each spring line of `example` with `members` in place of the members of
/// its assembly, where `pair` is the union of these.
fn springs_billed(example: &str, members: &str) -> Vec<usize> {
    let from = example.find("assembly(").expect("an assembly");
    let to = from + example[from..].find(");").expect("its end");
    let own = &example[from + "assembly(".len()..to];
    let line = example[..from].rfind('\n').expect("a line") + 1;
    let source = format!(
        "{}    let pair = union({own});\n{}assembly({members}{}",
        &example[..line],
        &example[line..from],
        &example[to..]
    );
    let r = compile(&source);
    assert!(r.accepted(), "{members}: {:?}", r.diagnostics);
    let design = r.design.as_ref().expect("an IR");
    let bom = datum_core::bom::Bom::of_emits(design, &r.emits);
    let springs = bom.lines.iter().filter(|l| {
        ["spring", "coil", "O-ring"]
            .iter()
            .any(|k| l.kind.ends_with(k))
    });
    springs.map(|l| l.qty).collect()
}

// Value: protects=every spring of a copied pair is in the bill once, however the copy was made; fails_when=a spring site is counted once although the machine has it several times; why_new=#451, only connectors were counted per place; seam=none; no_claim=none
#[test]
fn a_spring_is_counted_at_every_place_that_has_both_its_bearings() {
    let moved = "move(pair, 100mm, 0mm, 0mm)";
    let row = format!("linear_pattern({moved}, 2, 100mm, datum_z())");
    // The cap of `SPRUNG`, turned a quarter about the spring's axis and set 100mm aside.
    let turned = "move(rotate(move(cap, -12mm, -12mm, 0mm), 0, 0, 1, 90deg), 112mm, 12mm, 36mm)";
    for (members, springs) in [
        (format!("pair, {moved}"), 2),
        (format!("pair, {row}"), 3),
        (format!("pair, mirror({moved}, 1, 0, 0)"), 2),
        (format!("pair, {moved}, {moved}"), 2),
        (
            "base, cap, move(base, 100mm, 0mm, 0mm), move(cap, 100mm, 0mm, 36mm)".into(),
            2,
        ),
        (
            format!("base, cap, move(base, 100mm, 0mm, 0mm), {turned}"),
            2,
        ),
        (
            "base, cap, move(base, 100mm, 0mm, 0mm), move(cap, 100mm, 0mm, 50mm)".into(),
            1,
        ),
        ("pair, move(base, 100mm, 0mm, 0mm)".into(), 1),
    ] {
        assert_eq!(springs_billed(SPRUNG, &members), [springs], "{members}");
    }
}

// Value: protects=a spring written on a copy of its pair, too, is one spring there; fails_when=the copy is counted by both sites; why_new=the bearings on the copy are then given twice; seam=none; no_claim=connectors, which are counted by each that names a place
#[test]
fn a_spring_written_again_on_a_copy_is_one_spring() {
    let again = SPRUNG.replace(
        "    return assembly(base, cap);",
        "    let base2 = move(base, 100mm, 0mm, 0mm);
    let cap2 = move(cap, 100mm, 0mm, 0mm);
    let j = move(cylinder(1mm, 1mm, datum_z()), 100mm, 0mm, 0mm);
    glue(provide(base.j, Seat { d: 1mm }, j), provide(base2.j, Seat { d: 1mm }, j));
    glue(provide(base2.deck2, Seat { d: 1mm }, move(deck, 100mm, 0mm, 0mm)),
         provide(cap2.deck2, Seat { d: 1mm }, move(top, 100mm, 0mm, 0mm)));
    let a2 = provide(base2.seat2, Seat { d: 18mm }, move(pin, 100mm, 0mm, 0mm));
    let b2 = provide(cap2.seat2, Seat { d: 18mm }, move(hole, 100mm, 0mm, 0mm));
    spring(a2, b2, coil);
    return assembly(base, cap, base2, cap2);",
    );
    let r = compile(&again);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let bom = datum_core::bom::Bom::of_emits(r.design.as_ref().expect("an IR"), &r.emits);
    assert_eq!(bom.total_qty(), 2);
}

// Value: protects=two springs of one pair are each counted at every copy; fails_when=sites share a count or only one is multiplied; why_new=#451 with several sites; seam=none; no_claim=does not check that two coils fit one seat
#[test]
fn each_spring_of_a_copied_pair_is_counted() {
    let two = SPRUNG.replace(
        "    obligation(",
        "    spring(a, b, compression_spring(2mm, 16mm, 40mm, 6, spring_wire_dh));\n    obligation(",
    );
    let members = "pair, move(pair, 100mm, 0mm, 0mm), move(pair, 200mm, 0mm, 0mm)";
    assert_eq!(springs_billed(&two, members), [3, 3]);
}

// Value: protects=every kind of spring with a line in the bill is counted per copy; fails_when=only compression springs are multiplied; why_new=#451 names no kind; seam=none; no_claim=printed leaves and hinges have no line of their own
#[test]
fn every_kind_of_spring_is_counted_per_copy() {
    for example in [
        include_str!("../../../examples/disc_spring.datum"),
        include_str!("../../../examples/wave_spring.datum"),
        include_str!("../../../examples/extension_spring.datum"),
        include_str!("../../../examples/torsion_spring.datum"),
        include_str!("../../../examples/spring_o_ring.datum"),
        include_str!("../../../examples/printed_coil_spring.datum"),
        include_str!("../../../examples/spring_plunger.datum"),
    ] {
        let members = "pair, move(pair, 300mm, 0mm, 0mm)";
        assert_eq!(springs_billed(example, members), [2], "{example}");
    }
}

/// `SPRUNG` with `before` its obligation and `members` as its assembly; `pair` is base and cap.
fn sprung(before: &str, members: &str) -> (usize, usize) {
    let source = SPRUNG
        .replace("    obligation(", &format!("{before}    obligation("))
        .replace(
            "    return assembly(base, cap);",
            &format!("    let pair = union(base, cap);\n    return assembly({members});"),
        );
    bought(&source)
}

/// The quantity and the bonds in the bill of `source`.
fn bought(source: &str) -> (usize, usize) {
    let r = compile(source);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let bom = datum_core::bom::Bom::of_emits(r.design.as_ref().expect("an IR"), &r.emits);
    assert!(bom.error().is_none(), "{:?}", bom.error());
    (bom.total_qty(), bom.adhesive_joints)
}

const SECOND_SPRING: &str = "    spring(a, b, coil);\n";

// Value: protects=two springs written at one site are two at every copy, and writing one of them again on a copy adds none; fails_when=places hold no number, or the first spring takes the place of the second; why_new=the count was for one site at a place; seam=none; no_claim=does not check that two coils fit one seat
#[test]
fn two_springs_at_one_site_are_two_at_every_copy() {
    let moved = "pair, move(pair, 100mm, 0mm, 0mm)";
    assert_eq!(sprung(SECOND_SPRING, moved).0, 4);
    let three = "pair, move(pair, 100mm, 0mm, 0mm), move(pair, 200mm, 0mm, 0mm)";
    assert_eq!(sprung(SECOND_SPRING, three).0, 6);
}

/// Base and cap once more, 100 mm along x, glued together and to the first base.
const AGAIN: &str = "    let base2 = move(base, 100mm, 0mm, 0mm);
    let cap2 = move(cap, 100mm, 0mm, 0mm);
    let j = move(cylinder(1mm, 1mm, datum_z()), 100mm, 0mm, 0mm);
    glue(provide(base.j, Seat { d: 1mm }, j), provide(base2.j, Seat { d: 1mm }, j));
    glue(provide(base2.deck2, Seat { d: 1mm }, move(deck, 100mm, 0mm, 0mm)),
         provide(cap2.deck2, Seat { d: 1mm }, move(top, 100mm, 0mm, 0mm)));
";

fn again(written: &str) -> (usize, usize) {
    let source = SPRUNG.replace(
        "    return assembly(base, cap);",
        &format!("{AGAIN}{written}    return assembly(base, cap, base2, cap2);"),
    );
    bought(&source)
}

// Value: protects=glue and springs written again on a copy, from either end, are the ones that are there; fails_when=each connector or spring has places of its own; why_new=#484, and a spring declared from the opposite end was listed twice; seam=none; no_claim=none
#[test]
fn what_is_written_again_on_a_copy_is_one() {
    let same = "    let a2 = provide(base2.s, Seat { d: 18mm }, move(pin, 100mm, 0mm, 0mm));
    let b2 = provide(cap2.s, Seat { d: 18mm }, move(hole, 100mm, 0mm, 0mm));
    spring(a2, b2, coil);\n";
    let opposite = "    let down = rotate(cylinder(1mm, 1mm, datum_z()), 1, 0, 0, 180deg);
    let a2 = provide(cap2.s, Seat { d: 18mm }, move(down, 112mm, 12mm, 0mm));
    let b2 = provide(base2.s, Seat { d: 18mm }, move(down, 112mm, 12mm, 4mm));
    let rod = provide(base2.rod, Seat { d: 13mm }, move(pin, 100mm, 0mm, 0mm));
    spring(a2, b2, coil, spring_rod(rod, 0.7mm));\n";
    // Two springs, and the bonds: one between the two bases and one in each pair.
    assert_eq!(again(""), (2, 3));
    assert_eq!(again(same), (2, 3));
    assert_eq!(again(opposite), (2, 3));
}

// Value: protects=a screw written again on a copy is one screw, and other hardware written there is added; fails_when=places are kept per connector, or one connector takes the whole place; why_new=#484 for bought parts; seam=none; no_claim=that the two fit one hole
#[test]
fn a_screw_written_again_on_a_copy_is_one_screw() {
    let written = |hardware: &str| {
        let body = format!(
            "{BOLTED}    let up = move(base, 100mm, 0mm, 0mm);
    let top = move(lid, 100mm, 0mm, 0mm);
    bolt(provide(up.t, S {{ d: 3mm }}, move(cylinder(3mm, 1mm, datum_z()), 115mm, 15mm, 12mm)),
         provide(top.h, S {{ d: 3mm }}, move(cylinder(3mm, 1mm, datum_z()), 115mm, 15mm, 0mm)),
         {hardware});
    glue(provide(base.j, S {{ d: 3mm }}, move(cylinder(1mm, 1mm, datum_z()), 100mm, 0mm, 0mm)),
         provide(up.j, S {{ d: 3mm }}, move(cylinder(1mm, 1mm, datum_z()), 100mm, 0mm, 0mm)));
    emit assembly(base, lid, up, top);\n"
        );
        billed(&body).0
    };
    assert_eq!(written("cap_screw(M3, 10)"), 2);
    // One screw at each of the two places, and the washer at one.
    assert_eq!(written("cap_screw(M3, 10), plain_washer(M3)"), 3);
}

// Value: protects=the order of the members changes no count; fails_when=a place is read from the way the walk reached a part; why_new=a second reader saw a pair lost with the cap listed first; seam=none; no_claim=does not show on this branch after the merge of v0.46.32.0
#[test]
fn the_order_of_the_members_changes_no_count() {
    for members in [
        "cap, base, move(union(base, cap), 100mm, 0mm, 0mm)",
        "base, cap, move(union(base, cap), 100mm, 0mm, 0mm)",
        "cap, base, move(union(cap, base), 100mm, 0mm, 0mm)",
    ] {
        assert_eq!(sprung("", members), (2, 2), "{members}");
    }
}

/// `examples/compression_spring_travel.datum` without its spring, its keeper held by `keeper`,
/// with the members `members` in the poses 32 mm and 28 mm; `pair` is all three parts.
fn travel(keeper: &str, members: &str) -> (usize, usize) {
    let example = include_str!("../../../examples/compression_spring_travel.datum");
    let from = example.find("    let a = provide(").expect("the spring");
    let to = example.find("    return assembly(").expect("the members");
    let source = format!("{}{}", &example[..from], &example[to..])
        .replace(
            "    glue(provide(base.keeper_seat",
            "    KEEPER(provide(base.keeper_seat",
        )
        .replace("keeper_bore));", &format!("keeper_bore){keeper});"))
        .replace("KEEPER", if keeper.is_empty() { "glue" } else { "bolt" })
        .replace(
            "    return assembly(base, plunger, keeper);",
            &format!(
                "    let pair = union(base, plunger, keeper);\n    return assembly({members});"
            ),
        );
    bought(&source)
}

// Value: protects=two poses of one machine are bought once also where the pair is copied as a group; fails_when=the prints of the copied group, which differ between the poses, make two machines, or a copy without an edge of its own is not held by its pose; why_new=#483; seam=none; no_claim=the files of the export
#[test]
fn two_poses_with_a_copied_pair_are_bought_once() {
    let beside = "pair, move(pair, 300mm, 0mm, 0mm)";
    let copies = "move(pair, 300mm, 0mm, 0mm), move(pair, 600mm, 0mm, 0mm)";
    for members in [beside, copies] {
        assert_eq!(travel("", members), (0, 2), "{members}");
        assert_eq!(travel(", cap_screw(M3, 10)", members), (2, 0), "{members}");
    }
    let spring = include_str!("../../../examples/compression_spring_travel.datum").replace(
        "    return assembly(base, plunger, keeper);",
        &format!("    let pair = union(base, plunger, keeper);\n    return assembly({beside});"),
    );
    assert_eq!(bought(&spring), (2, 2));
}

// Value: protects=two machines with copied groups that differ in what is installed or in their number of copies are each bought; fails_when=copied groups are compared by their parts alone; why_new=the comparison of groups is new with #483; seam=none; no_claim=none
#[test]
fn machines_with_copied_groups_that_differ_are_each_bought() {
    let example = include_str!("../../../examples/compression_spring_travel.datum");
    let from = example.find("fn plunger_fixture").expect("the fixture");
    let to = example.find("fn main").expect("main");
    let fixture = |name: &str, screw: &str, members: &str| {
        let own = &example[from..to];
        let own = &own[..own.find("    let a = provide(").expect("the spring")];
        let own = own
            .replace("plunger_fixture", name)
            .replace("    glue(", "    bolt(")
            .replace(
                "keeper_bore));",
                &format!("keeper_bore), cap_screw({screw}));"),
            );
        format!(
            "{own}    let pair = union(base, plunger, keeper);\n    return assembly({members});\n}}\n"
        )
    };
    let two = "move(pair, 300mm, 0mm, 0mm), move(pair, 600mm, 0mm, 0mm)";
    let three =
        "move(pair, 300mm, 0mm, 0mm), move(pair, 600mm, 0mm, 0mm), move(pair, 900mm, 0mm, 0mm)";
    let both = |screw: &str, members: &str| {
        bought(&format!(
            "{}{}{}fn main() {{\n    process fdm;\n    emit one();\n    emit two(at: 28mm);\n}}\n",
            &example[..from],
            fixture("one", "M3, 10", two),
            fixture("two", screw, members),
        ))
        .0
    };
    assert_eq!(both("M3, 10", two), 2);
    assert_eq!(both("M3, 12", two), 4);
    assert_eq!(both("M3, 10", three), 5);
}

// Value: protects=the limit counts what is kept, so memory does not grow with the number of connectors and springs; fails_when=each may keep as many places as one alone; why_new=100 springs in 100,000 pairs built 20,000,000 records; seam=none; no_claim=the memory in bytes
#[test]
fn places_of_all_connectors_together_are_limited() {
    let mut body = String::from(
        "    let base = box(30mm, 30mm, 12mm);
    let lid = box(30mm, 30mm, 5mm);\n",
    );
    for x in [5, 15, 25] {
        body += &format!(
            "    glue(provide(base.a{x}, S {{ d: 3mm }}, move(cylinder(1mm, 1mm, datum_z()), {x}mm, 15mm, 12mm)),
         provide(lid.a{x}, S {{ d: 3mm }}, move(cylinder(1mm, 1mm, datum_z()), {x}mm, 15mm, 0mm)));\n"
        );
    }
    body += "    let row = linear_pattern(union(base, lid), 400, 100mm, datum_z());
    emit assembly(linear_pattern(row, 1000, 100000mm, datum_z()));\n";
    let r = design(&body);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let bom = datum_core::bom::Bom::of_emits(r.design.as_ref().expect("an IR"), &r.emits);
    assert_eq!(bom.error().and_then(|e| e.code).as_deref(), Some("E0359"));
}
