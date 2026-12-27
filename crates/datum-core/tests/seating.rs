//! A connector seats the part it names, whatever the order of the members, or the design is
//! rejected with an error that names it (`E0336`, `E0337`, `E0338`). Kernel-free: the solved
//! poses are what every build, export and check places the parts by.

use datum_core::assembly::{build_graph, solve, Transform};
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

// Value: protects=a connector inside a group that no assembly solves is an error where it would move a part; fails_when=the connector is dropped and the part stays where it was built; why_new=new code; seam=none; no_claim=none
#[test]
fn a_connector_in_a_group_that_is_no_assembly_is_e0338() {
    let post = "    let post = move(box(5mm, 5mm, 50mm), -20mm, 0mm, 0mm);\n";
    for emit in WRAPPED {
        let r = design(&format!("{BASE_AND_LID}{post}    emit {emit};\n"));
        let (code, text) = error(&r);
        assert_eq!(code, "E0338", "{emit}: {text}");
        assert!(text.contains("10mm from its seat"), "{emit}: {text}");
        assert!(text.contains("emit assembly("), "{emit}: {text}");
        // Where every part stands in its seat already, the design is right as it is.
        let built = BASE_AND_LID.replace(
            "let lid = box(30mm, 30mm, 4mm);",
            "let lid = move(box(30mm, 30mm, 4mm), 0mm, 0mm, 10mm);",
        );
        let r = design(&format!("{built}{post}    emit {emit};\n"));
        assert!(r.accepted(), "{emit}: {:?}", r.diagnostics);
    }
    // Turned in place, it would be turned back.
    let turned = BASE_AND_LID.replace(
        "let lid = box(30mm, 30mm, 4mm);",
        "let lid = move(rotate(box(30mm, 30mm, 4mm), 0, 0, 1, 90deg), 0mm, 0mm, 10mm);",
    );
    let r = design(&format!("{turned}    emit fuse(base, lid);\n"));
    let (code, text) = error(&r);
    assert_eq!(code, "E0338", "{text}");
    assert!(text.contains(", 90° from its seat"), "{text}");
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
    // From other shapes of the parts nothing places them.
    let r = design(&format!(
        "{BASE_AND_LID}    let view = move(cut(union(base, fillet(lid, 1mm)), box(9mm, 9mm, 99mm)), 50mm, 0mm, 0mm);
    emit assembly(base, lid, view);\n"
    ));
    assert_eq!(error(&r).0, "E0338");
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
/// patterns of the parts stand between them in any order. A design is right when all parts of the
/// machine stand to each other as in the finished one and nothing else has moved; it may be
/// rejected only where the rule says so.
// Value: protects=no order of the members and no copy, jig or pattern among them puts a part anywhere but where its connectors say; fails_when=the order decides which member is seated, or a dropped connector goes unnoticed; why_new=every other test has a design somebody thought of; seam=none; no_claim=glue only, boxes only
#[test]
fn random_machines_are_seated_right_in_every_order_or_rejected() {
    let mut r = Random(0x5ea7);
    let (mut seated, mut rejected) = (0, 0);
    for case in 0..120 {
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
        // How the interface's shape goes into the member: it is the member, the member is cut
        // from it or fused with it, or it is moved into place.
        let mut only_moved = vec![false; n];
        for i in 0..n {
            let size = [(); 3].map(|()| 4 + r.below(20));
            let solid = format!("box({}mm, {}mm, {}mm)", size[0], size[1], size[2]);
            let there = built[i].source(&format!("roh{i}"));
            let (part, member) = match r.below(4) {
                0 => (there, format!("teil{i}")),
                1 => (
                    there,
                    format!("cut(teil{i}, {})", built[i].source("box(2mm, 2mm, 2mm)")),
                ),
                2 => (
                    there,
                    format!("fuse({}, teil{i})", built[i].source("box(3mm, 3mm, 30mm)")),
                ),
                _ => {
                    only_moved[i] = true;
                    (format!("roh{i}"), built[i].source(&format!("teil{i}")))
                }
            };
            src += &format!(
                "    let roh{i} = {solid};\n    let teil{i} = {part};\n    let m{i} = {member};\n"
            );
        }
        for i in 1..n {
            let j = r.below(i);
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
        let mut equal = false;
        for x in 0..r.below(4) {
            let i = r.below(n);
            let extra = match r.below(4) {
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
                _ => format!("mirror(m{i}, 1, 0, 0)"),
            };
            src += &format!("    let x{x} = {extra};\n");
            members.push(format!("x{x}"));
        }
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
            let expected = if equal {
                Some("E0336")
            } else if (wrap || order[0] >= n) && !in_place {
                Some("E0338")
            } else {
                None
            };
            if let Some(code) = expected {
                let got = codes(&d);
                assert!(
                    got.contains(&code),
                    "case {case}: {code}, not {got:?}\n{full}"
                );
                // Without the connector that could mean two parts, others hang in the air.
                let rest = |c: &&str| *c == code || (equal && *c == "E0338");
                assert!(got.iter().all(rest), "case {case}: {got:?}\n{full}");
                rejected += 1;
                continue;
            }
            assert!(d.accepted(), "case {case}: {:?}\n{full}", d.diagnostics);
            if wrap {
                continue;
            }
            let at = poses(&d);
            let mut machine: Option<Transform> = None;
            for (pose, &m) in at.iter().zip(&order) {
                let pose = pose.unwrap_or(Transform::IDENTITY);
                if m >= n {
                    assert_eq!(pose, Transform::IDENTITY, "case {case}\n{full}");
                    continue;
                }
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
        seated > 120 && rejected > 50,
        "{seated} seated, {rejected} rejected"
    );
}
