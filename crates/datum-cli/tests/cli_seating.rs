//! Where the parts stand in the exported STEP: a connector seats the part it names whatever the
//! order of the members, and `pocket_to_fit` sinks its pocket in the middle of the base wherever
//! the base is. Every expected box is worked out by hand from the source. Requires the default
//! `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

/// A process-unique scratch directory, created empty.
fn scratch(stem: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("datum_cli_seating_{stem}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("scratch dir");
    d
}

/// Run `datum <args...>` in `dir`: (exit code, stdout and stderr).
fn run(dir: &Path, args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", "off")
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    let text = [&out.stdout, &out.stderr].map(|b| String::from_utf8_lossy(b).into_owned());
    (out.status.code(), text.concat())
}

/// Each body of a STEP file as `datum inspect` measures it: its volume and its box, minimum then
/// maximum corner.
fn bodies(dir: &Path, step: &str) -> Vec<(f64, [f64; 6])> {
    let (code, text) = run(dir, &["inspect", step]);
    assert_eq!(code, Some(0), "{text}");
    let number = |s: &str| {
        s.parse::<f64>()
            .unwrap_or_else(|e| panic!("{s}: {e}\n{text}"))
    };
    let mut volumes = Vec::new();
    let mut boxes = Vec::new();
    for line in text.lines().map(str::trim_start) {
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["volume", v, ..] => volumes.push(number(v)),
            ["box", "x", x, "y", y, "z", z, ..] => {
                let ends = [x, y, z].map(|r| r.split_once("..").expect("a range"));
                let [x, y, z] = ends.map(|(a, b)| (number(a), number(b)));
                boxes.push([x.0, y.0, z.0, x.1, y.1, z.1]);
            }
            _ => {}
        }
    }
    assert_eq!(volumes.len(), boxes.len(), "{text}");
    volumes.into_iter().zip(boxes).collect()
}

fn assert_box(got: [f64; 6], want: [f64; 6], what: &str) {
    let off = got.iter().zip(want).map(|(a, b)| (a - b).abs());
    assert!(
        off.fold(0.0, f64::max) < 1e-3,
        "{what}: {got:?}, not {want:?}"
    );
}

fn build(dir: &Path, name: &str, src: &str) -> Vec<(f64, [f64; 6])> {
    let (file, step) = (format!("{name}.datum"), format!("{name}.step"));
    std::fs::write(dir.join(&file), src).expect("write the design");
    let (code, text) = run(dir, &["build", &file, "-o", &step]);
    assert_eq!(code, Some(0), "{name}: {text}");
    bodies(dir, &step)
}

const BASE_AND_LID: &str = "struct S { d: Length }
fn main() { process fdm;
    let base = box(30mm, 30mm, 10mm);
    let lid = box(30mm, 30mm, 4mm);
    glue(provide(base.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)), provide(lid.b, S { d: 1mm }, lid));
    let copy = move(lid, 40mm, 0mm, 0mm);
    let jig = cut(move(box(60mm, 60mm, 6mm), -10mm, -10mm, -3mm), lid);
    obligation(interference(base, lid) <= 0.0, fdm);
";

// Value: protects=the exported file has the part itself in the seat, the copy and the jig where they were built; fails_when=the first member with the part in its construction is seated; why_new=no STEP was measured with a copy or a jig listed first; seam=none; no_claim=none
#[test]
fn the_step_has_the_right_part_in_the_seat_in_every_order() {
    let dir = scratch("order");
    let base = [0.0, 0.0, 0.0, 30.0, 30.0, 10.0];
    let lid = [0.0, 0.0, 10.0, 30.0, 30.0, 14.0];
    let copy = [40.0, 0.0, 0.0, 70.0, 30.0, 4.0];
    let jig = [-10.0, -10.0, -3.0, 50.0, 50.0, 3.0];
    for (name, members, want) in [
        ("copy_first", "base, copy, lid", [base, copy, lid]),
        ("copy_last", "base, lid, copy", [base, lid, copy]),
        ("jig_first", "base, jig, lid", [base, jig, lid]),
    ] {
        let src = format!("{BASE_AND_LID}    emit assembly({members});\n}}\n");
        let got = build(&dir, name, &src);
        assert_eq!(got.len(), 3, "{name}: {got:?}");
        for ((_, got), want) in got.iter().zip(want) {
            assert_box(*got, want, name);
        }
        let (code, text) = run(&dir, &["verify", &format!("{name}.datum")]);
        assert_eq!(code, Some(0), "{name}: {text}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=each placed copy of a fused pair is exported with the lid on its base; fails_when=the copies take the connector from the fused body, which then keeps the lid inside the base; why_new=two copies were an error; seam=none; no_claim=none
#[test]
fn the_step_has_the_lid_in_its_seat_in_every_placed_copy_of_a_pair() {
    let dir = scratch("placed_pairs");
    let got = build(
        &dir,
        "fused_twice",
        "struct S { d: Length }
fn main() { process fdm;
    let base = box(30mm, 30mm, 10mm);
    let lid = box(30mm, 30mm, 4mm);
    glue(provide(base.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)), provide(lid.b, S { d: 1mm }, lid));
    let pair = fuse(base, lid);
    emit assembly(move(pair, 50mm, 0mm, 0mm), move(pair, 90mm, 0mm, 0mm));
}
",
    );
    assert_eq!(got.len(), 2, "{got:?}");
    assert_box(got[0].1, [50.0, 0.0, 0.0, 80.0, 30.0, 14.0], "the first");
    assert_box(got[1].1, [90.0, 0.0, 0.0, 120.0, 30.0, 14.0], "the second");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=the exported file has a body that is fused with a copy of the base on that base, and a moved group in the seat of its interface; fails_when=the group in the fused body is asked for the connector, or the parts listed beside the moved group are taken for it; why_new=the first was an error, the second stayed 50 mm off in silence; seam=none; no_claim=none
#[test]
fn the_step_has_a_fused_copy_and_a_moved_group_in_their_seats() {
    let dir = scratch("copies");
    let src = format!(
        "{BASE_AND_LID}    emit assembly(base, fuse(lid, move(base, 28mm, 0mm, 0mm)));\n}}\n"
    )
    .replace("    obligation(interference(base, lid) <= 0.0, fdm);\n", "");
    let got = build(&dir, "fused", &src);
    assert_eq!(got.len(), 2, "{got:?}");
    assert_box(got[0].1, [0.0, 0.0, 0.0, 30.0, 30.0, 10.0], "the base");
    assert_box(got[1].1, [0.0, 0.0, 10.0, 58.0, 30.0, 20.0], "the lid");
    let got = build(
        &dir,
        "group",
        "struct S { d: Length }
fn main() { process fdm;
    let base = box(30mm, 30mm, 10mm);
    let a = move(box(5mm, 5mm, 5mm), 0mm, 0mm, 20mm);
    let b = move(box(5mm, 5mm, 5mm), 10mm, 0mm, 20mm);
    let pair = union(a, b);
    glue(provide(base.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 10mm, 10mm)),
         provide(pair.f, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 20mm)));
    emit assembly(base, move(pair, 50mm, 0mm, 0mm), a, b);
}
",
    );
    let mut boxes: Vec<[f64; 6]> = got.iter().map(|b| b.1).collect();
    boxes.sort_by(|p, q| {
        p[1].total_cmp(&q[1])
            .then(p[0].total_cmp(&q[0]))
            .then(p[2].total_cmp(&q[2]))
    });
    let want = [
        [0.0, 0.0, 0.0, 30.0, 30.0, 10.0],
        [0.0, 0.0, 20.0, 5.0, 5.0, 25.0],
        [10.0, 0.0, 20.0, 15.0, 5.0, 25.0],
        [0.0, 10.0, 10.0, 5.0, 15.0, 15.0],
        [10.0, 10.0, 10.0, 15.0, 15.0, 15.0],
    ];
    assert_eq!(boxes.len(), want.len(), "{boxes:?}");
    for (got, want) in boxes.into_iter().zip(want) {
        assert_box(got, want, "the pair");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=in the exported file a body fused with a part of the assembly is one body where it was built, and a section view and a moved group have the parts in their seats, also where the assembly has the same group somewhere else (#320, #323); fails_when=the places of the assembly's members reach into a part, or the same group is built once for both; why_new=one body was two in the STEP; seam=none; no_claim=none
#[test]
fn the_step_has_groups_inside_parts_where_their_own_connectors_put_them() {
    let dir = scratch("groups");
    let foot = "    let foot = move(box(30mm, 30mm, 5mm), 0mm, 60mm, 0mm);
    glue(provide(foot.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 60mm, 5mm)),
         provide(base.u, S { d: 1mm }, box(1mm, 1mm, 1mm)));
    let paar = union(base, lid);\n";
    let on_foot = [
        [0.0, 60.0, 0.0, 30.0, 90.0, 5.0],
        [0.0, 60.0, 5.0, 30.0, 90.0, 15.0],
        [0.0, 60.0, 15.0, 30.0, 90.0, 19.0],
    ];
    let source = BASE_AND_LID.replace("    obligation(interference(base, lid) <= 0.0, fdm);\n", "");
    let step = |name: &str, emits: &str| {
        let src = format!("{source}{foot}    {emits}\n}}\n");
        build(&dir, name, &src)
    };
    let arm = "move(box(5mm, 5mm, 30mm), 28mm, 0mm, 0mm)";
    for (name, members) in [
        ("fused_last", format!("foot, base, lid, fuse(base, {arm})")),
        ("fused_third", format!("foot, base, fuse(base, {arm}), lid")),
        ("fused_paar", format!("foot, paar, fuse(base, {arm})")),
    ] {
        let mut got = step(name, &format!("emit assembly({members});"));
        let fused = got
            .iter()
            .position(|(_, b)| b[3] > 32.0)
            .unwrap_or_else(|| panic!("{name}: {got:?}"));
        let (volume, at) = got.remove(fused);
        assert_box(at, [0.0, 0.0, 0.0, 33.0, 30.0, 30.0], name);
        assert!((volume - 9650.0).abs() < 1e-3, "{name}: {volume}");
        assert_eq!(got.len(), 3, "{name}: {got:?}");
        for ((_, got), want) in got.into_iter().zip(on_foot) {
            assert_box(got, want, name);
        }
    }
    // The group itself is in the assembly, and moved as one beside it.
    let got = step(
        "group_twice",
        "emit assembly(foot, paar, move(paar, 90mm, 0mm, 0mm));",
    );
    let beside = [
        [90.0, 0.0, 0.0, 120.0, 30.0, 10.0],
        [90.0, 0.0, 10.0, 120.0, 30.0, 14.0],
    ];
    assert_eq!(got.len(), 5, "{got:?}");
    for ((_, got), want) in got.into_iter().zip(on_foot.into_iter().chain(beside)) {
        assert_box(got, want, "group_twice");
    }
    // The section view is what is emitted first, and the assembly has no say in it.
    let half = "move(box(40mm, 40mm, 100mm), 15mm, -5mm, -5mm)";
    let view = format!("cut(paar, {half})");
    let alone = step("view", &format!("emit {view};"));
    let boxes: Vec<[f64; 6]> = alone.iter().map(|b| b.1).collect();
    assert_eq!(boxes.len(), 2, "{boxes:?}");
    assert_box(boxes[0], [0.0, 0.0, 0.0, 15.0, 30.0, 10.0], "view");
    assert_box(boxes[1], [0.0, 0.0, 10.0, 15.0, 30.0, 14.0], "view");
    let in_front = step(
        "view_in_front",
        &format!("emit assembly(foot, paar, {view});"),
    );
    assert_eq!(in_front[3..], alone, "{in_front:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=an obligation on two parts that a connector joins inside a part measures them where they are in there; fails_when=a part in its seat is told as a moved copy, so that a section view leaves every obligation of the machine open; why_new=such a view was an error; seam=none; no_claim=what a view has only a piece of and leaves open
#[test]
fn what_a_connector_has_seated_inside_a_part_is_measured_there() {
    let dir = scratch("measured");
    let half = "move(box(40mm, 40mm, 100mm), 15mm, -5mm, -5mm)";
    for emits in [
        "emit fuse(base, lid);".to_string(),
        "emit move(union(base, lid), 50mm, 0mm, 0mm);".to_string(),
        format!("emit cut(union(base, lid), {half}); emit assembly(base, lid);"),
        format!("emit assembly(base, lid); emit cut(union(base, lid), {half});"),
        format!("emit cut(union(base, lid), {half});"),
        format!("emit assembly(base, lid, move(cut(union(base, lid), {half}), 60mm, 0mm, 0mm));"),
    ] {
        let src = format!(
            "{BASE_AND_LID}    obligation(clearance(base, lid) >= 0mm, fdm);\n    {emits}\n}}\n"
        );
        // The lid on the base, and one that connectors sink into it by 2 mm.
        for (deep, at) in [
            (false, "0mm, 0mm, 10mm)), provide(lid"),
            (true, "0mm, 0mm, 8mm)), provide(lid"),
        ] {
            let src = src.replace("0mm, 0mm, 10mm)), provide(lid", at);
            std::fs::write(dir.join("view.datum"), src).expect("write the design");
            let (code, text) = run(&dir, &["verify", "view.datum"]);
            match deep {
                false => assert_eq!(code, Some(0), "{emits}: {text}"),
                // (A view alone has less of them, so that says nothing.)
                true => assert!(
                    code == Some(1) || code == Some(3) && emits.starts_with("emit cut"),
                    "{emits}: {text}"
                ),
            }
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// What `datum verify` says of each obligation of the design, in their order: the first word, and what it is about.
fn verdicts(dir: &Path, src: &str) -> Vec<(String, String)> {
    std::fs::write(dir.join("verdicts.datum"), src).expect("write the design");
    let (_, text) = run(dir, &["verify", "verdicts.datum"]);
    let told = text.lines().filter_map(|line| {
        let (verdict, about) = line.split_once(": ")?;
        let about = about.split_once(" [fdm]")?.0;
        let is = ["PASS", "FAIL", "INDETERMINATE"].contains(&verdict);
        is.then(|| (verdict.to_string(), about.to_string()))
    });
    let told: Vec<_> = told.collect();
    assert_eq!(
        told.len(),
        src.matches("obligation(").count(),
        "{src}\n{text}"
    );
    told
}

/// Three parts on top of each other, 1 mm apart or 5 mm into each other, and one beside them. The second and the
/// third are either written there, or somewhere else with connectors that put them there.
fn stack(apart: bool, built: Option<[&str; 2]>, obligations: &str, emits: &str) -> String {
    let marker = "box(1mm, 1mm, 1mm)";
    let (b, e) = if apart { (11, 22) } else { (5, 9) };
    let parts = match built {
        None => format!(
            "    let b = move(box(10mm, 10mm, 10.5mm), 0mm, 0mm, {b}mm);
    let e = move(box(10mm, 10mm, 11mm), 0mm, 0mm, {e}mm);\n"
        ),
        Some([at_b, at_e]) => format!(
            "    let b = move(box(10mm, 10mm, 10.5mm), {at_b});
    let e = move(box(10mm, 10mm, 11mm), {at_e});
    glue(provide(a.t, S {{ d: 1mm }}, move({marker}, 0mm, 0mm, {b}mm)), provide(b.b, S {{ d: 1mm }}, move({marker}, {at_b})));
    glue(provide(b.t, S {{ d: 1mm }}, move(move({marker}, 0mm, 0mm, {}mm), {at_b})), provide(e.b, S {{ d: 1mm }}, move({marker}, {at_e})));\n",
            e - b
        ),
    };
    format!(
        "struct S {{ d: Length }}
fn main() {{ process fdm;
    let a = box(10mm, 10mm, 10mm);
{parts}    let c = move(box(10mm, 10mm, 12mm), 0mm, 40mm, 0mm);
    let nick = move(box(1mm, 1mm, 1mm), 0mm, 40mm, 0mm);
    a.material = pla; b.material = pla; e.material = pla;
    let ab = union(a, b);
    let ae = union(a, e);
    let abe = union(a, b, e);
{obligations}    {emits}
}}
"
    )
}

/// Where the parts are built that connectors move: somewhere, or both in the first part.
const BUILT: [[&str; 2]; 2] = [
    ["3mm, 80mm, 7mm", "-60mm, 0mm, 7mm"],
    ["0mm, 0mm, 0mm", "0mm, 0mm, 0mm"],
];

// Value: protects=a group that an obligation names is measured with its parts in the seats that connectors give them, in every part it is in; fails_when=what the solids share is measured where they were built, or left open since they were moved; why_new=two cubes 1 mm apart had a volume between 1000 and 2000 mm³ (INDETERMINATE), then a `fuse` that is all of the deliverable one of 2000 where they overlap (a false pass); seam=discharge::Layout; no_claim=a measuring shape, which is cut where the parts are built
#[test]
fn an_obligation_on_a_group_sees_its_parts_in_their_seats() {
    let dir = scratch("named");
    let mm3 = "1mm * 1mm * 1mm, fdm);\n";
    let obligations = format!(
        "    obligation(volume(ab) >= 2000 * {mm3}    obligation(volume(ab) <= 2000 * {mm3}    obligation(volume(ae) >= 2090 * {mm3}    obligation(volume(ae) <= 2050 * {mm3}    obligation(volume(abe) <= 3000 * {mm3}    obligation(mass(ab) <= 0.024N / standard_gravity(), fdm);
    obligation(interference(ab) <= 0.0, fdm);
    obligation(interference(abe) <= 0.0, fdm);
    obligation(clearance(a, b) >= 0.9mm, fdm);
    obligation(clearance(ab, c) >= 29mm, fdm);\n"
    );
    let mut decided = 0;
    for emits in [
        "emit fuse(a, b, e, c);",
        "emit fuse(union(ab, e), c);",
        "emit move(union(abe, c), 50mm, 0mm, 0mm);",
        "emit cut(union(a, b, e, c), nick);",
        "emit cut(union(abe, c), nick); emit assembly(abe, c);",
        "emit cut(union(abe, c), nick); emit move(rotate(union(abe, c), 1, 2, 3, 40deg), 9mm, 0mm, 0mm);",
        "emit assembly(c, move(abe, 0mm, 0mm, 3mm));",
    ] {
        for apart in [true, false] {
            let by_hand = verdicts(&dir, &stack(apart, None, &obligations, emits));
            for built in BUILT {
                let seated = verdicts(&dir, &stack(apart, Some(built), &obligations, emits));
                for (seated, by_hand) in seated.iter().zip(&by_hand) {
                    // (Two copies that the author moves are more than one place, whoever puts their parts together.)
                    let open = by_hand.0 == "INDETERMINATE";
                    decided += usize::from(!open);
                    assert!(open || seated == by_hand, "{apart} {built:?} {emits}: {seated:?}, {by_hand:?}");
                }
            }
        }
    }
    assert!(decided > 150, "{decided}");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=parts that are in different groups inside one another are never measured as they were built; fails_when=a move into a seat is left out although no group has both parts; why_new=a proposal for the test above passed `volume(ae) <= 2050` of two solids 12 mm apart (2100); seam=held::is_one_group; no_claim=that such a volume is known: it may stay open
#[test]
fn parts_of_groups_inside_groups_are_never_measured_where_they_were_built() {
    let dir = scratch("nested");
    let mm3 = "1mm * 1mm * 1mm, fdm);\n";
    let obligations = format!(
        "    obligation(volume(ae) <= 2050 * {mm3}    obligation(volume(ae) >= 2090 * {mm3}    obligation(volume(ab) <= 2000 * {mm3}    obligation(volume(ab) >= 2000 * {mm3}    obligation(volume(abe) <= 3000 * {mm3}    obligation(interference(ae) <= 0.0, fdm);
    obligation(interference(abe) <= 0.0, fdm);
    obligation(clearance(a, e) >= 0.9mm, fdm);
    obligation(clearance(ab, e) >= 0.9mm, fdm);\n"
    );
    let mut decided = 0;
    for emits in [
        "emit fuse(fuse(a, b), e, c);",
        "emit fuse(a, fuse(b, e), c);",
        "emit cut(union(fuse(a, b), e, c), nick); emit assembly(fuse(a, b), e, c);",
        "emit fuse(c, fuse(fuse(fuse(a, b), move(nick, 0mm, 20mm, 0mm)), e));",
        "emit fuse(fuse(a, b), e, c); emit assembly(a, b, e, c);",
        "emit fuse(a, b, c); emit fuse(b, e);",
    ] {
        for apart in [true, false] {
            let by_hand = verdicts(&dir, &stack(apart, None, &obligations, emits));
            for built in BUILT {
                let seated = verdicts(&dir, &stack(apart, Some(built), &obligations, emits));
                for (seated, by_hand) in seated.iter().zip(&by_hand) {
                    let open = seated.0 == "INDETERMINATE";
                    assert!(
                        open || seated == by_hand,
                        "{apart} {built:?} {emits}: {seated:?}, {by_hand:?}"
                    );
                    decided += usize::from(!open);
                }
            }
        }
    }
    assert!(decided > 100, "{decided}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// `a`, and `b` that two connectors set 4 mm above it with `c` between them. Where nothing puts `c` there `b` stays as it
/// was built, 5 mm into `a` in two directions: 1750 mm³, and else 2000.
fn two_ways(emits: &str, obligations: &str) -> String {
    format!(
        "struct S {{ d: Length }}
fn main() {{
    process fdm {{ infill: 1.0 }};
    let a = box(10mm, 10mm, 10mm);
    let b = move(box(10mm, 10mm, 10mm), 5mm, 0mm, 5mm);
    let c = box(10mm, 10mm, 4mm);
    let d = move(box(5mm, 10mm, 10mm), 15mm, 0mm, 5mm);
    let nick = move(box(1mm, 1mm, 1mm), 0mm, 9mm, 0mm);
    let block = move(box(40mm, 40mm, 40mm), -5mm, -5mm, -5mm);
    let marker = box(1mm, 1mm, 1mm);
    glue(provide(a.t, S {{ d: 1mm }}, move(marker, 0mm, 0mm, 10mm)), provide(c.b, S {{ d: 1mm }}, marker));
    glue(provide(c.t, S {{ d: 1mm }}, move(marker, 5mm, 0mm, 4mm)), provide(b.b, S {{ d: 1mm }}, move(marker, 5mm, 0mm, 5mm)));
    a.material = pla; b.material = pla; c.material = pla; d.material = pla;
    let ab = union(a, b);
{obligations}    {emits}
}}
"
    )
}

// Value: protects=a group is measured in every deliverable that has all its parts, and in every group of one, with the places that they have there: a bound passes only where all of them meet it, and one that does not is the answer; fails_when=a deliverable that has the parts in groups inside one another is left out beside one that lists them, or two that differ are only told as open; why_new=`volume(ab) >= 1900` passed with 1750 mm³ in the first of two deliverables; seam=held::Held::places_of; no_claim=where a deliverable has the parts only rounded
#[test]
fn a_group_is_measured_in_every_deliverable_that_has_its_parts() {
    let dir = scratch("everywhere");
    let mm3 = "1mm * 1mm * 1mm";
    let obligations: String = [
        &format!("volume(ab) >= 1900 * {mm3}"),
        &format!("volume(ab) <= 1900 * {mm3}"),
        &format!("volume(ab) >= 1700 * {mm3}"),
        &format!("volume(ab) == 1750 * {mm3}"),
        "mass(ab) >= 0.0231N / standard_gravity()",
        "mass(ab) <= 0.0231N / standard_gravity()",
        "clearance(a, b) >= 3mm",
        "clearance(a, b) <= 3mm",
    ]
    .map(|claim| format!("    obligation({claim}, fdm);\n"))
    .concat();
    let built = "emit fuse(a, fuse(b, d));";
    let seated = "emit fuse(a, c, b);";
    let both = "FFPFFFFF";
    for (emits, want) in [
        (built.to_string(), "FPPPFPFP"),
        (seated.to_string(), "PFPFPFPF"),
        (format!("{built} {seated}"), both),
        (format!("{seated} {built}"), both),
        (format!("{built} {seated} emit fuse(b, d);"), both),
        (format!("emit fuse(a, c); {seated} {built}"), both),
        (format!("{built} emit assembly(a, c, b);"), both),
        (
            format!("emit linear_pattern(fuse(a, fuse(b, d)), 2, 50mm, datum_z()); {seated}"),
            both,
        ),
        (
            format!("{built} emit linear_pattern(fuse(a, c, b), 2, 50mm, datum_z());"),
            both,
        ),
        // (Where the copies of a bolt circle stand nothing says, but each is as it was built.)
        (
            format!("emit circular_pattern(fuse(a, fuse(b, d)), 3, 50mm, datum_z()); {seated}"),
            "FFIFFFIF",
        ),
        // Two groups of one deliverable.
        (
            "emit assembly(fuse(a, c, b), move(fuse(a, fuse(b, d)), 50mm, 0mm, 0mm));".to_string(),
            "FFIFFFII",
        ),
        // What something is cut from holds less than that.
        (
            format!("emit cut(fuse(a, fuse(b, d)), nick); {seated}"),
            "FFPFFFIF",
        ),
        // A block that is cut with them has none of them.
        (
            format!("{built} emit cut(block, fuse(a, c, b));"),
            "FPPPFPFP",
        ),
        (
            format!("{seated} emit cut(block, fuse(a, fuse(b, d)));"),
            "PFPFPFPF",
        ),
        // The group is emitted itself, and the other deliverable has `b` in a seat of another group.
        (
            "emit fuse(ab, d); emit fuse(a, c, fuse(b, d));".to_string(),
            "FIIIFIFI",
        ),
    ] {
        let told = verdicts(&dir, &two_ways(&emits, &obligations));
        let told: String = told.iter().map(|(verdict, _)| &verdict[..1]).collect();
        assert_eq!(told, want, "{emits}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=no command writes a file of a design whose connector is not followed; fails_when=build, export or the assembly leave the check out; why_new=the codes are new; seam=none; no_claim=none
#[test]
fn nothing_is_written_where_a_connector_is_not_followed() {
    let dir = scratch("refused");
    for (name, emit, code) in [
        (
            "moved",
            "move(union(jig, base, lid), 50mm, 0mm, 0mm)",
            "E0338",
        ),
        (
            "section",
            "cut(union(jig, base, lid), move(box(40mm, 40mm, 100mm), 15mm, -5mm, -5mm))",
            "E0338",
        ),
        (
            "equal",
            "assembly(base, copy, move(lid, 80mm, 0mm, 0mm))",
            "E0336",
        ),
    ] {
        let file = format!("{name}.datum");
        let src = format!("{BASE_AND_LID}    emit {emit};\n}}\n");
        std::fs::write(dir.join(&file), src).expect("write the design");
        for args in [
            vec!["build", &file, "-o", "out.step"],
            vec!["export", &file, "-o", "out"],
            vec!["assembly", &file],
            vec!["verify", &file],
        ] {
            let (exit, text) = run(&dir, &args);
            assert_eq!(exit, Some(1), "{args:?}: {text}");
            assert!(text.contains(code), "{args:?}: {text}");
        }
        assert!(!dir.join("out.step").exists() && !dir.join("out").exists());
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// The plug of `examples/vendor`: 12 mm wide, 18 mm high, on the Z axis.
fn with_plug(stem: &str) -> PathBuf {
    let dir = scratch(stem);
    let plug = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/vendor/plug.step");
    std::fs::copy(plug, dir.join("plug.step")).expect("copy the plug");
    dir
}

fn pocketed(base: &str, fit: &str) -> String {
    format!(
        "import_geometry plug \"plug.step\";
fn main() {{ process fdm;
    let block = {base};
    let pocket = pocket_to_fit(block, plug.mate_outer, {fit});
    emit pocket;
}}
"
    )
}

/// The volume the pocket took from the block, which `datum inspect` finds round `middle`.
fn pocket_volume(dir: &Path, name: &str, base: &str, middle: [f64; 2]) -> f64 {
    let plain = format!("fn main() {{ process fdm;\n    emit {base};\n}}\n");
    let whole = build(dir, &format!("{name}_whole"), &plain);
    let cut = build(dir, name, &pocketed(base, "g6"));
    assert_eq!(cut.len(), 1, "{name}: {cut:?}");
    assert_box(cut[0].1, whole[0].1, name);
    // What a pin of the pocket's place and just under its size shares with the block: nothing.
    let probe = format!(
        "{}    let pin = move(cylinder(11.9mm, 200mm, datum_z()), {:?}mm, {:?}mm, -80mm);
    obligation(interference(pocket, pin) <= 0.0, fdm);\n}}\n",
        pocketed(base, "g6").trim_end().trim_end_matches('}'),
        middle[0],
        middle[1]
    );
    let file = format!("{name}_probe.datum");
    std::fs::write(dir.join(&file), probe).expect("write the design");
    let (code, text) = run(dir, &["verify", &file]);
    assert_eq!(code, Some(0), "{name}: {text}");
    whole[0].0 - cut[0].0
}

// Value: protects=the pocket is in the middle of the base wherever the base is and whatever shape it has; fails_when=a base that is no plain box at the origin is taken as one at (0, 0) and 1000 mm high; why_new=every pocket test had a box or a shelled box at the origin; seam=none; no_claim=a base with no material in its middle is refused, not searched
#[test]
fn the_pocket_is_in_the_middle_of_any_base() {
    let dir = with_plug("pocket");
    let plain = pocket_volume(&dir, "plain", "box(60mm, 40mm, 25mm)", [30.0, 20.0]);
    // A pocket of about 12 mm through 25 mm.
    assert!((plain - 2828.0).abs() < 20.0, "{plain}");
    for (name, base, middle) in [
        (
            "moved",
            "move(box(60mm, 40mm, 25mm), 5mm, 0mm, 0mm)",
            [35.0, 20.0],
        ),
        (
            "lifted",
            "move(box(60mm, 40mm, 25mm), -200mm, 70mm, 33mm)",
            [-170.0, 90.0],
        ),
        (
            "holed",
            "cut(box(60mm, 40mm, 25mm), move(cylinder(4mm, 40mm, datum_z()), 6mm, 6mm, -5mm))",
            [30.0, 20.0],
        ),
        (
            "turned",
            "rotate(box(60mm, 40mm, 25mm), 0, 0, 1, 90deg)",
            [-20.0, 30.0],
        ),
        (
            "on_edge",
            "rotate(box(60mm, 25mm, 40mm), 1, 0, 0, 90deg)",
            [30.0, -20.0],
        ),
        ("round", "cylinder(50mm, 25mm, datum_z())", [0.0, 0.0]),
        // A bore that leaves the ends of the box, and one that takes a whole end away (#313).
        (
            "bored",
            "bore_hole(box(60mm, 40mm, 25mm), 8mm, datum_z())",
            [30.0, 20.0],
        ),
        (
            "bored_open",
            "bore_hole(box(100mm, 40mm, 25mm), 82mm, datum_z())",
            [54.5, 20.0],
        ),
        (
            "fused",
            "fuse(box(60mm, 40mm, 25mm), move(box(20mm, 40mm, 25mm), 55mm, 0mm, 0mm))",
            [37.5, 20.0],
        ),
    ] {
        let volume = pocket_volume(&dir, name, base, middle);
        assert!(
            (volume - plain).abs() < 1e-3,
            "{name}: {volume}, not {plain}"
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=the fit gate measures the plug in its pocket, not somewhere else; fails_when=the seat of the plug and the pocket come from different places, or the seat stays behind when a connector moves the pocket; why_new=a moved base passed with 957 mm of play; seam=none; no_claim=none
#[test]
fn the_fit_is_measured_in_the_pocket_wherever_it_is() {
    let dir = with_plug("fit");
    let verdict = |name: &str, src: &str| {
        let file = format!("{name}.datum");
        std::fs::write(dir.join(&file), src).expect("write the design");
        let (code, text) = run(&dir, &["verify", &file]);
        let measured: Vec<String> = text
            .lines()
            .filter_map(|l| l.split_once("measured ").map(|(_, m)| m.to_string()))
            .collect();
        assert!(!measured.is_empty(), "{name}: {text}");
        (code, measured)
    };
    for fit in ["g6", "p6"] {
        let plain = verdict("plain", &pocketed("box(60mm, 40mm, 25mm)", fit));
        // The press fit cannot hold on the plug as it is, the sliding fit does.
        assert_eq!(plain.0, Some(i32::from(fit == "p6")), "{fit}: {plain:?}");
        let seated = "let foot = move(box(90mm, 90mm, 5mm), 300mm, 0mm, 0mm);
    glue(provide(foot.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 310mm, 10mm, 5mm)),
         provide(pocket.b, S { d: 1mm }, box(1mm, 1mm, 1mm)));
    emit assembly(foot, pocket);";
        let in_assembly = pocketed("box(60mm, 40mm, 25mm)", fit)
            .replace("fn main", "struct S { d: Length }\nfn main")
            .replace("emit pocket;", seated);
        for (name, src) in [
            ("moved", pocketed("move(box(60mm, 40mm, 25mm), 5mm, 0mm, 0mm)", fit)),
            ("seated", in_assembly),
            // Where the source has put the plug says nothing about its seat.
            (
                "plug_elsewhere",
                pocketed("box(60mm, 40mm, 25mm)", fit)
                    .replace("let pocket", "let far = move(rotate(plug, 1, 0, 0, 90deg), 500mm, 0mm, 0mm);\n    let pocket")
                    .replace("plug.mate_outer", "far.mate_outer"),
            ),
        ] {
            assert_eq!(verdict(name, &src), plain, "{fit} {name}");
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=the bought part is seated by its mate face wherever it stands in its file and whichever way it points there (#310), in a pocket, its bevel and a fitted channel; fails_when=the file's origin and +Z are taken for those of the mate face; why_new=a press fit passed with 64 mm of play; seam=none; no_claim=none
#[test]
fn a_bought_part_is_seated_by_its_mate_face_wherever_its_file_has_it() {
    let dir = with_plug("mate");
    let verify = |name: &str, src: &str| {
        let file = format!("{name}.datum");
        std::fs::write(dir.join(&file), src).expect("write the design");
        let (code, text) = run(&dir, &["verify", &file]);
        let measured: Vec<f64> = text
            .lines()
            .filter_map(|l| Some(l.split_once("measured ")?.1))
            .filter_map(|told| {
                let numbers = told.split_whitespace();
                let bare = |w: &str| w.trim_end_matches("mm³").trim_end_matches("mm").to_string();
                numbers.map(bare).find_map(|w| w.parse().ok())
            })
            .collect();
        (code, measured, text)
    };
    let shapes = [
        ("plain", "cylinder(12mm, 18mm, datum_z())"),
        (
            "headed",
            "fuse(cylinder(12mm, 18mm, datum_z()), move(cylinder(20mm, 4mm, datum_z()), 0mm, 0mm, 18mm))",
        ),
        (
            "keyed",
            "cut(cylinder(12mm, 18mm, datum_z()), move(box(3mm, 3mm, 40mm), 5mm, -1.5mm, -5mm))",
        ),
        (
            "sloped",
            "cut(cylinder(12mm, 22mm, datum_z()), move(rotate(box(60mm, 60mm, 40mm), 1, 0, 0, 20deg), -30mm, -30mm, 7mm))",
        ),
    ];
    let places = [
        ("aside", "move(PART, 100mm, 0mm, 0mm)"),
        ("below", "move(PART, 0mm, 0mm, -70mm)"),
        (
            "lying",
            "move(rotate(PART, 0, 1, 0, 90deg), 3mm, -40mm, 8mm)",
        ),
        ("lying_back", "rotate(PART, 1, 0, 0, 90deg)"),
        (
            "tilted",
            "move(rotate(PART, 1, 2, 0, 37deg), 5mm, 6mm, 7mm)",
        ),
    ];
    let to_file = |name: &str, shape: &str| {
        build(
            &dir,
            name,
            &format!("fn main() {{ process fdm; emit {shape}; }}\n"),
        );
    };
    let pocket = |part: &str, fit: &str, bevel: bool| {
        let src =
            pocketed("box(60mm, 40mm, 25mm)", fit).replace("plug.step", &format!("{part}.step"));
        match bevel {
            true => src.replace(
                "emit pocket;",
                &format!("emit insertion_bevel(pocket, pocket.edge_top, plug.mate_outer, 0.15mm, 3mm, {fit});"),
            ),
            false => src,
        }
    };
    let channel = |part: &str, face: &str| {
        format!(
            "import_geometry plug \"{part}.step\";
fn main() {{ process fdm;
    let block = box(60mm, 40mm, 30mm);
    emit insertion_channel_fit(block, plug, block.{face}, 20mm, g6);
}}
"
        )
    };
    for (shape, source) in shapes {
        to_file(shape, source);
        for (place, moved) in places {
            let there = format!("{shape}_{place}");
            to_file(&there, &moved.replace("PART", source));
            for (fit, bevel) in [("p6", false), ("g6", false), ("p6", true)] {
                let want = verify("home", &pocket(shape, fit, bevel));
                let got = verify("away", &pocket(&there, fit, bevel));
                let what = format!("{there} {fit} {bevel}");
                assert_eq!(want.0, Some(i32::from(fit == "p6")), "{what}: {}", want.2);
                assert_eq!(got.0, want.0, "{what}: {}", got.2);
                let off = got.1.iter().zip(&want.1).map(|(a, b)| (a - b).abs());
                assert!(
                    got.1.len() == want.1.len()
                        && got.1.len() > 1
                        && off.fold(0.0, f64::max) < 0.01,
                    "{what}: {:?}, not {:?}",
                    got.1,
                    want.1
                );
            }
        }
        for face in ["face_top", "face_xmax"] {
            let want = build(&dir, "channel", &channel(shape, face));
            let got = build(&dir, "channel", &channel(&format!("{shape}_lying"), face));
            assert_eq!(got.len(), 1);
            assert!(
                (got[0].0 - want[0].0).abs() < 0.01,
                "{shape} {face}: {got:?}, not {want:?}"
            );
        }
    }
    // One that is sloped at both ends goes as far as its highest point, and a flat one tells no seat.
    to_file(
        "both_sloped",
        "cut(cut(cylinder(12mm, 22mm, datum_z()), move(rotate(box(60mm, 60mm, 40mm), 1, 0, 0, 20deg), -30mm, -30mm, 7mm)), move(rotate(box(60mm, 60mm, 40mm), 1, 0, 0, 20deg), -30mm, -30mm, -49.5mm))",
    );
    for (fit, code) in [("p6", 1), ("g6", 0)] {
        let (got, _, text) = verify("sloped_ends", &pocket("both_sloped", fit, false));
        assert_eq!(got, Some(code), "{fit}: {text}");
    }
    let (code, _, text) = verify(
        "flat",
        &pocket("plain", "p6", false).replace("mate_outer", "mate_face"),
    );
    assert_eq!(code, Some(3), "{text}");
    let text = text.split_whitespace().collect::<Vec<_>>().join(" ");
    assert!(text.contains("is flat, so it has no axis"), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=the part is seated by the very face that its pocket was sized by, not by another one as wide and as long; fails_when=the face is looked for again by its numbers; why_new=the gate passed with a collar that stands 18 mm deep in the wall; seam=MateMeasurement::start; no_claim=none
#[test]
fn a_part_with_two_equal_lands_is_seated_by_the_one_that_was_measured() {
    let dir = scratch("lands");
    // (The flat makes the lower land the smaller one.)
    build(
        &dir,
        "plug",
        "fn main() { process fdm;
    let lower = cut(cylinder(12mm, 18mm, datum_z()), move(box(20mm, 20mm, 40mm), 5mm, -10mm, -5mm));
    let neck = move(cylinder(10mm, 1.2mm, datum_z()), 0mm, 0mm, 17.9mm);
    let collar = move(cylinder(18mm, 2mm, datum_z()), 0mm, 0mm, 19mm);
    emit fuse(lower, neck, collar, move(cylinder(12mm, 18mm, datum_z()), 0mm, 0mm, 21mm));
}
",
    );
    let src = pocketed("box(60mm, 40mm, 25mm)", "g6");
    std::fs::write(dir.join("lands.datum"), src).expect("write the design");
    let (code, text) = run(&dir, &["verify", "lands.datum"]);
    assert_eq!(code, Some(1), "{text}");
    assert!(text.contains("FAIL: interference(pocket"), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a pocket whose part has no seat stays open, also where another pocket seats the same part; fails_when=the seats are told by the part alone; why_new=the fit of a flat face passed in the seat of the pocket below it; seam=Lowered::seat; no_claim=none
#[test]
fn a_pocket_never_uses_the_seat_of_another_one() {
    let dir = scratch("two_pockets");
    build(
        &dir,
        "plug",
        "fn main() { process fdm;
    emit fuse(cylinder(12mm, 18mm, datum_z()), move(cylinder(20mm, 2mm, datum_z()), 0mm, 0mm, 18mm));
}
",
    );
    let src = pocketed("box(60mm, 40mm, 25mm)", "g6").replace(
        "emit pocket;",
        "emit pocket_to_fit(pocket, plug.mate_face, g6);",
    );
    std::fs::write(dir.join("two.datum"), src).expect("write the design");
    let (code, text) = run(&dir, &["verify", "two.datum"]);
    assert_eq!(code, Some(3), "{text}");
    assert!(
        text.contains("2 passed, 0 failed, 2 indeterminate"),
        "{text}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a pocket that would remove nothing is an error; fails_when=the empty cut is accepted; why_new=a base open in its middle was cut at the origin; seam=none; no_claim=none
#[test]
fn a_base_that_is_open_in_the_middle_is_refused() {
    let dir = with_plug("open");
    let ring = "cut(cylinder(60mm, 20mm, datum_z()), move(cylinder(30mm, 40mm, datum_z()), 0mm, 0mm, -5mm))";
    std::fs::write(dir.join("ring.datum"), pocketed(ring, "g6")).expect("write the design");
    let (code, text) = run(&dir, &["build", "ring.datum", "-o", "ring.step"]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("E0456") && text.contains("removes nothing"),
        "{text}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a pocket that opens through both sides of a slim base is an error, a hole that it meets is none; fails_when=the wall is judged by the bounding box alone; why_new=a bar at 45 degrees was cut in two and accepted; seam=none; no_claim=a pocket that opens one side only is accepted
#[test]
fn a_pocket_that_cuts_its_base_in_pieces_is_refused() {
    let dir = with_plug("pieces");
    let bar = "rotate(box(60mm, 8mm, 25mm), 0, 0, 1, 45deg)";
    let two = format!("union({bar}, move(box(4mm, 4mm, 25mm), 38mm, 0mm, 0mm))");
    for (name, base, words) in [
        ("bar", bar, "had 1 body and has 2"),
        ("two", two.as_str(), "had 2 bodies and has 3"),
    ] {
        std::fs::write(dir.join("bar.datum"), pocketed(base, "g6")).expect("write the design");
        let (code, text) = run(&dir, &["build", "bar.datum", "-o", "bar.step"]);
        assert_eq!(code, Some(1), "{name}: {text}");
        let text = text.split_whitespace().collect::<Vec<_>>().join(" ");
        assert!(
            text.contains("E0456") && text.contains(words),
            "{name}: {text}"
        );
    }
    // A screw hole that the pocket meets, and a base of two bodies that keeps both.
    let hole = "cut(box(60mm, 40mm, 25mm), move(rotate(cylinder(4mm, 90mm, datum_z()), 0, 1, 0, 90deg), -9mm, 20mm, 12mm))";
    let pair = "union(box(60mm, 40mm, 25mm), move(box(60mm, 2mm, 25mm), 0mm, 41mm, 0mm))";
    for (name, base, bodies) in [("hole", hole, 1), ("pair", pair, 2)] {
        assert_eq!(
            build(&dir, name, &pocketed(base, "g6")).len(),
            bodies,
            "{name}"
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=the part that a pocket or a channel is made for is seated, not the body with the pocket; fails_when=the second operand counts as material of the body; why_new=the kernel-free test has no imported part; seam=none; no_claim=the bevel
#[test]
fn the_part_that_a_pocket_is_made_for_is_seated() {
    let dir = with_plug("insert");
    let foot = [-20.0, 0.0, 0.0, -10.0, 10.0, 5.0];
    for (n, tray) in [
        "pocket_to_fit(block, plug.mate_outer, g6)",
        "insertion_channel(block, plug, block.face_top, 20mm, 0.3mm)",
    ]
    .into_iter()
    .enumerate()
    {
        let src = format!(
            "import_geometry plug \"plug.step\";
struct S {{ d: Length }}
fn main() {{ process fdm;
    let foot = move(box(10mm, 10mm, 5mm), -20mm, 0mm, 0mm);
    let block = box(60mm, 40mm, 30mm);
    let tray = {tray};
    glue(provide(foot.t, S {{ d: 1mm }}, move(box(1mm, 1mm, 1mm), -15mm, 5mm, 5mm)),
         provide(plug.b, S {{ d: 1mm }}, box(1mm, 1mm, 1mm)));
    emit assembly(foot, tray, fillet(plug, 0.5mm));
}}
"
        );
        let got = build(&dir, &format!("insert{n}"), &src);
        assert_eq!(got.len(), 3, "{tray}: {got:?}");
        assert_box(got[0].1, foot, tray);
        assert_box(got[1].1, [0.0, 0.0, 0.0, 60.0, 40.0, 30.0], tray);
        assert_box(got[2].1, [-21.0, -1.0, 5.0, -9.0, 11.0, 23.0], tray);
    }
    let _ = std::fs::remove_dir_all(&dir);
}
