//! What is said where no way in was found for a part and nothing shows that there is none: INDETERMINATE, exit 3, with
//! the part, how far it comes and what it meets there; and that no command takes that for a pass. Requires the default
//! `occt` feature.

use std::path::Path;
use std::process::Command;

mod designs;

/// A snapped pair, and a sleeve on a post of its cup. The collar of the post is `wide`, and `more` is on the cup.
fn machine((wide, more): (&str, &str)) -> String {
    format!(
        "struct Seat {{ d: Length }}

// A bar of square section from z0 to z1, for the post beside the joint.
fn bar(w: Length, z0: Length, z1: Length) -> Solid {{
    return move(extrude(rect_profile(w, w), z1 - z0, datum_z()), 56mm, 0mm, z0);
}}

fn main() {{
    process fdm;
    let j = ball_joint(10mm, 20deg, 360deg, snap, pla);
    let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
    let top = 4mm + j.receiver_bottom + j.mover_top;
    let cup = fuse(move(box(66mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, bar(12mm, 0mm, 60mm), bar({wide}, 57mm, 60mm){more});
    cup.material = pla;
    let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
    let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, top), ball);
    hanger.material = pla;
    joint(sock, ball);
    let sleeve = cut(bar(20mm, 4mm, 16mm), bar(12.6mm, 3mm, 17mm));
    let at = move(cylinder(1mm, 1mm, datum_z()), 56mm, 8mm, 4mm);
    glue(provide(cup.top, Seat {{ d: 1mm }}, at), provide(sleeve.foot, Seat {{ d: 1mm }}, at));
    emit assembly(cup, hanger, sleeve);
}}
"
    )
}

/// The hole of the sleeve is 12.6 mm square. The collar over it does not get through, and no proof is asked about a part
/// with a joint that bends.
const NOT_PROVEN: (&str, &str) = ("15mm", "");
/// And a roof of the cup itself, 8.5 mm over the hanger, whose ball needs 10 mm to leave its socket.
const PROVEN: (&str, &str) = (
    "15mm",
    ", move(box(20mm, 40mm, 4mm), 0mm, -20mm, 0mm), move(box(20mm, 3mm, top + 9.5mm), 0mm, 17mm, 0mm), \
     move(box(20mm, 3mm, top + 9.5mm), 0mm, -20mm, 0mm), move(box(20mm, 40mm, 1mm), 0mm, -20mm, top + 8.5mm)",
);
const FITS: (&str, &str) = ("12mm", "");

struct Run {
    exit: Option<i32>,
    out: String,
    err: String,
}

fn datum(dir: &Path, args: &[&str]) -> Run {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", dir.join("cache"))
        .output()
        .expect("run datum");
    let [stdout, stderr] =
        [out.stdout, out.stderr].map(|s| String::from_utf8_lossy(&s).into_owned());
    Run {
        exit: out.status.code(),
        out: stdout,
        err: stderr,
    }
}

// Value: protects=the part, how far it comes (57 - 16 = 41 mm, by the design), the direction and what is in its way
// there, in the line and in --json; fails_when=one of them is lost, or the line says that there is no order;
// why_new=#517; seam=none; no_claim=how far a part comes round a corner.
#[test]
fn a_part_without_a_way_is_named_with_what_it_meets() {
    let dir = designs::scratch("no_way_said");
    std::fs::write(dir.join("m.datum"), machine(NOT_PROVEN)).expect("write the design");
    let said = datum(&dir, &["assembly", "m.datum", "--brief"]);
    assert_eq!(said.exit, Some(3), "{}{}", said.out, said.err);
    let line = said
        .out
        .lines()
        .find(|l| l.contains("no way found"))
        .expect("the line");
    let start = "INDETERMINATE: no way found for `sleeve` (part #2): taken out of its place, it comes 41 mm up (+Z), \
                 and there `cup` (part #0) is in its way; tried: straight along the mates";
    assert!(line.starts_with(start), "{line}");
    assert!(!said.out.contains("NO-ORDER"), "{}", said.out);
    assert!(!said.err.contains("OK:"), "{}", said.err);

    let said = datum(&dir, &["assembly", "m.datum", "--json"]);
    let records = said
        .out
        .lines()
        .map(|l| serde_json::from_str::<serde_json::Value>(l).expect("JSON"));
    let order = records
        .into_iter()
        .find(|r| r["check"] == "insertion order")
        .expect("the order");
    assert_eq!(order["status"], "indeterminate", "{order}");
    assert!(
        ["no-way-found", "work-limit"].contains(&order["reason"].as_str().expect("a reason")),
        "{order}"
    );
    assert_eq!(order["part"], "sleeve", "{order}");
    assert!(
        (order["farthest_mm"].as_f64().expect("a length") - 41.0).abs() < 0.1,
        "{order}"
    );
    assert_eq!(
        order["direction"],
        serde_json::json!([0.0, 0.0, 1.0]),
        "{order}"
    );
    assert_eq!(order["in_the_way"], serde_json::json!(["cup"]), "{order}");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=no command takes a machine for good because a way in was only not found: it is refused with exit 3, or
// written on demand with exit 3, and with a proof it is refused with exit 1 whatever is asked for; the second run, out of
// the cache of the gate, says the same; fails_when=exit 0, a file without --allow-indeterminate, or a proof that the cache
// or --allow-indeterminate loses; why_new=#517; seam=none; no_claim=the Fusion push itself (it takes what export wrote).
#[test]
fn no_command_takes_it_for_a_pass() {
    let dir = designs::scratch("no_way_commands");
    let write =
        |wide| std::fs::write(dir.join("m.datum"), machine(wide)).expect("write the design");
    let commands: [(&[&str], Option<&str>); 5] = [
        (&["assembly", "m.datum"], None),
        (&["verify", "m.datum"], None),
        (&["build", "m.datum", "-o", "m.step"], Some("m.step")),
        (&["export", "m.datum", "-o", "parts"], Some("parts")),
        (&["assembly", "m.datum", "-o", "a.step"], Some("a.step")),
    ];
    for (wide, exit, code) in [(NOT_PROVEN, 3, "[W0721]"), (PROVEN, 1, "[E0737]")] {
        write(wide);
        for _ in 0..2 {
            for (command, file) in commands {
                let said = datum(&dir, command);
                let all = format!("{wide:?} {command:?}\n{}{}", said.out, said.err);
                assert_eq!(said.exit, Some(exit), "{all}");
                assert!(command == commands[0].0 || said.err.contains(code), "{all}");
                assert!(file.is_none_or(|f| !dir.join(f).exists()), "{all}");
            }
        }
        for (command, file) in commands.into_iter().filter_map(|(c, f)| Some((c, f?))) {
            let said = datum(&dir, &[command, &["--allow-indeterminate"]].concat());
            let all = format!("{wide:?} {command:?}\n{}{}", said.out, said.err);
            assert_eq!(said.exit, Some(exit), "{all}");
            assert_eq!(dir.join(file).exists(), exit == 3, "{all}");
            let _ = std::fs::remove_file(dir.join(file));
            let _ = std::fs::remove_dir_all(dir.join(file));
        }
    }
    // The same machine with a post that the sleeve fits.
    write(FITS);
    let said = datum(&dir, &["assembly", "m.datum"]);
    assert_eq!(said.exit, Some(0), "{}{}", said.out, said.err);
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a bolt that has no hole in one of the parts it holds is proven not to go in, and one that has them all
// is not; fails_when=a missing hole is only "not found" (exit 3) or a good bolt is refused; why_new=#517 made every
// verdict without a proof INDETERMINATE; seam=none; no_claim=a hole that is too narrow for the thread only.
#[test]
fn a_bolt_without_a_hole_is_no_way_that_was_not_found() {
    let dir = designs::scratch("no_way_hole");
    for (block, plate, exit) in [
        ("3.3mm", "0.5mm", 1),
        ("0.5mm", "4.5mm", 1),
        ("3.3mm", "3.3mm", 1),
        ("3.3mm", "4.5mm", 0),
    ] {
        let source = format!(
            "struct Seat {{ d: Length }}
fn slab(z0: Length, z1: Length) -> Solid {{ return move(box(30mm, 30mm, z1 - z0), 0mm, 0mm, z0); }}
fn hole(d: Length, z0: Length, z1: Length) -> Solid {{ return move(cylinder(d, z1 - z0, datum_z()), 15mm, 15mm, z0); }}
fn main() {{
    process fdm;
    let block = cut(slab(0mm, 12mm), hole({block}, 3mm, 13mm));
    let plate = cut(slab(12mm, 16mm), hole({plate}, 11mm, 17mm));
    let at = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 12mm);
    let beside = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 12mm);
    bolt(provide(block.thread, Seat {{ d: 4mm }}, at), provide(plate.hole, Seat {{ d: 4mm }}, at), cap_screw(M4, 12));
    glue(provide(block.top, Seat {{ d: 1mm }}, beside), provide(plate.foot, Seat {{ d: 1mm }}, beside));
    emit assembly(block, plate);
}}
"
        );
        std::fs::write(dir.join("m.datum"), source).expect("write the design");
        let said = datum(&dir, &["assembly", "m.datum"]);
        let all = format!("{block} {plate}\n{}{}", said.out, said.err);
        assert_eq!(said.exit, Some(exit), "{all}");
        assert_eq!(said.out.contains("NO-ORDER: "), exit == 1, "{all}");
        assert_eq!(said.out.contains("OBSTRUCTED: "), exit == 1, "{all}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=the washer of a bolt that stands in a third part is a proof like the bolt itself; fails_when=only
// screws are read (the head is clear of the rib here); why_new=it was lost when the hardware became one list;
// seam=none; no_claim=a washer without a locator.
#[test]
fn a_washer_in_a_third_part_is_proven() {
    let dir = designs::scratch("no_way_washer");
    // The washer is 9 mm wide and the head 7: the rib begins 3.55 mm beside the axis.
    let source = "struct Seat { d: Length }
fn block(x: Length, y: Length, z: Length, at: Length) -> Solid { return move(box(x, y, z), 0mm, 0mm, at); }
fn main() {
    process fdm;
    let base = cut(block(30mm, 30mm, 12mm, 0mm), move(cylinder(3.3mm, 12mm, datum_z()), 15mm, 15mm, 3mm));
    let plate = cut(block(30mm, 30mm, 4mm, 12mm), move(cylinder(4.5mm, 6mm, datum_z()), 15mm, 15mm, 11mm));
    let rib = move(box(5mm, 10mm, 6mm), 18.55mm, 10mm, 16mm);
    let at = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 12mm);
    let on = move(cylinder(1mm, 1mm, datum_z()), 22mm, 15mm, 16mm);
    bolt(provide(base.thread, Seat { d: 4mm }, at), provide(plate.hole, Seat { d: 4mm }, at), cap_screw(M4, 12), plain_washer(M4));
    glue(provide(plate.top, Seat { d: 1mm }, on), provide(rib.foot, Seat { d: 1mm }, on));
    emit assembly(base, plate, rib);
}
";
    std::fs::write(dir.join("m.datum"), source).expect("write the design");
    let said = datum(&dir, &["assembly", "m.datum"]);
    let proof = "proven: `ISO 7089 M4` and `rib` (part #2) collide where they stand";
    assert!(said.out.contains(proof), "{}{}", said.out, said.err);
    assert_eq!(said.exit, Some(1));
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=of many stuck parts the first three are told with how far they come (37.5 - 13 = 24.5 mm, by the design),
// the others are counted, and the line says that the search ended at its limit; fails_when=it reads as if all ways had been
// looked at; why_new=#574; seam=none; no_claim=which of the searches ended there.
#[test]
fn a_search_that_ends_at_its_limit_says_so() {
    let (mut posts, mut rings, mut names) = (String::new(), String::new(), String::new());
    for i in 0..10 {
        let x = 20.0 + 40.0 * f64::from(i);
        // (The head is wider than the hole of the ring, and narrower than its diagonal: no proof.)
        posts += &format!(
            ", move(cylinder(10mm, 30.5mm, z), {x}mm, 20mm, 7.5mm), move(cylinder(13mm, 6mm, z), {x}mm, 20mm, 37.5mm)"
        );
        let (left, on) = (x - 5.3, x + 9.0);
        rings += &format!(
            "    let ring_{i} = cut(move(cylinder(24mm, 5mm, z), {x}mm, 20mm, 8mm), move(box(10.6mm, 10.6mm, 7mm), {left}mm, 14.7mm, 7mm));
    let on_{i} = move(m, {on}mm, 20mm, 8mm);
    glue(provide(base.r{i}, Seat {{ d: 1mm }}, on_{i}), provide(ring_{i}.b, Seat {{ d: 1mm }}, on_{i}));
"
        );
        names += &format!(", ring_{i}");
    }
    let source = format!(
        "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let base = fuse(box(400mm, 40mm, 8mm){posts});
{rings}    emit assembly(base{names});
}}
"
    );
    let dir = designs::scratch("no_way_limit");
    std::fs::write(dir.join("m.datum"), source).expect("write the design");
    let said = datum(&dir, &["assembly", "m.datum", "--json"]);
    assert_eq!(said.exit, Some(3), "{}{}", said.out, said.err);
    let records = said
        .out
        .lines()
        .map(|l| serde_json::from_str::<serde_json::Value>(l).expect("JSON"));
    let order = records
        .into_iter()
        .find(|r| r["check"] == "insertion order")
        .expect("the order");
    let text = order["text"].as_str().expect("a text");
    let who =
        "no way found for `ring_0` (part #1), `ring_1` (part #2), `ring_2` (part #3) and 7 more; ";
    assert!(text.starts_with(who), "{text}");
    assert_eq!(
        text.matches(" comes 24.5 mm up (+Z), and there `base` (part #0) is in its way")
            .count(),
        3,
        "{text}"
    );
    assert!(text.contains("ended at its limit of work"), "{text}");
    assert_eq!(order["reason"], "work-limit");
    assert_eq!(order["others"].as_array().map(Vec::len), Some(2), "{order}");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a part comes as far as the first thing it meets (16.55 - 8.3 = 8.25 mm, by the design), also where that and
// the part itself are thinner than two looked-at poses are apart; fails_when=the poses alone are asked: they miss the flange
// and tell of the head at 29.2 mm; why_new=second reader; seam=none; no_claim=a sweep that could not be judged.
#[test]
fn a_part_comes_as_far_as_the_first_thin_thing_in_its_way() {
    let source = "struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let post = move(cylinder(10mm, 30.5mm, z), 20mm, 20mm, 7.5mm);
    let flange = move(cylinder(13mm, 0.3mm, z), 20mm, 20mm, 16.55mm);
    let head = move(cylinder(13mm, 6mm, z), 20mm, 20mm, 37.5mm);
    let base = fuse(box(40mm, 40mm, 8mm), post, flange, head);
    let hole = move(box(10.6mm, 10.6mm, 7mm), 14.7mm, 14.7mm, 7mm);
    let ring = cut(move(cylinder(24mm, 0.3mm, z), 20mm, 20mm, 8mm), hole);
    let on = move(m, 29mm, 20mm, 8mm);
    glue(provide(base.r, Seat { d: 1mm }, on), provide(ring.b, Seat { d: 1mm }, on));
    emit assembly(base, ring);
}
";
    let dir = designs::scratch("no_way_thin_flange");
    std::fs::write(dir.join("m.datum"), source).expect("write the design");
    let said = datum(&dir, &["assembly", "m.datum"]);
    let far =
        "taken out of its place, it comes 8.2 mm up (+Z), and there `base` (part #0) is in its way";
    assert!(said.out.contains(far), "{}{}", said.out, said.err);
    assert_eq!(said.exit, Some(3));
    let _ = std::fs::remove_dir_all(&dir);
}
