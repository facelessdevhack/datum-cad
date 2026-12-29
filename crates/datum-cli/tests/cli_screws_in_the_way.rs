//! What runs into the screws, washers and nuts of a machine: a part that moves past them, and one that stands where a nut is.
//! Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn fixture(name: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
    std::fs::read_to_string(path.join(name)).expect("a fixture")
}

/// `source` with each of these texts, which it has to have, replaced.
fn with(source: &str, changes: &[(&str, &str)]) -> String {
    let mut out = source.to_string();
    for (from, to) in changes {
        assert!(out.contains(from), "no `{from}`");
        out = out.replace(from, to);
    }
    out
}

/// The exit code and everything that was printed.
fn run(command: &[&str], source: &str) -> (Option<i32>, String) {
    let dir = tempfile::tempdir().expect("a folder");
    let path: PathBuf = dir.path().join("design.datum");
    std::fs::write(&path, source).expect("write the design");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(command)
        .arg(&path)
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    let text = [out.stdout, out.stderr].map(|t| String::from_utf8_lossy(&t).to_string());
    (out.status.code(), text.concat())
}

fn assembly(source: &str) -> (Option<i32>, String) {
    run(&["assembly"], source)
}

/// The lever's bolts without a locator.
const LOOSE: [(&str, &str); 2] = [
    ("d: 3mm }, one)", "d: 3mm })"),
    ("d: 3mm }, two)", "d: 3mm })"),
];

fn lever(lift: &str, changes: &[(&str, &str)]) -> String {
    let source = fixture("hardware/lever_over_screws.datum");
    let lift = format!("emit rig({lift});");
    with(&with(&source, &[("emit rig(10.5mm);", &lift)]), changes)
}

// Value: protects=a lever that meets the head of a screw 1.5 mm or 0.1 mm deep fails, and the line names head and lid (#512);
// fails_when=screws are left out of the sweep, with a locator or without one; why_new=only panel nuts were swept; seam=none;
// no_claim=the driver value
#[test]
fn a_lever_that_meets_the_head_of_a_screw_fails() {
    for (lift, bolts) in [("10.5mm", 2), ("11.9mm", 1)] {
        for loose in [&[][..], &LOOSE].into_iter().take(bolts) {
            let (code, out) = assembly(&lever(lift, loose));
            assert_eq!(code, Some(1), "{lift}: {out}");
            let told =
                "FAIL: `lever` / `lid` — `lever` and the head of `ISO 4762 M3x10` on `lid` collide";
            assert!(out.contains(told), "{lift}: {out}");
            assert!(
                out.contains("`lever` and the head of `ISO 4762 M3x10-2` on `lid` collide"),
                "{lift}: {out}"
            );
            let places = out.contains("in each of the 2 places it may be in");
            assert_eq!(places, !loose.is_empty(), "{lift}: {out}");
        }
    }
}

// Value: protects=right machines stay right: a lever that rides on the heads as on two pads, one 0.3 mm over them, one over heads
// that are sunk in the lid, and one that stops before them; fails_when=touching is a collision, a head is taken for as wide or
// high as it is not, or a pair with a screw is left undecided; why_new=the screws are in the sweep; seam=none; no_claim=gaps
// above 1 mm
#[test]
fn a_lever_that_misses_the_screws_passes() {
    let sunk = [
        (
            "both(3.4mm, 4mm, 10mm)",
            "fuse(both(3.4mm, 4mm, 10mm), both(6.5mm, 7mm, 10mm))",
        ),
        ("cap_screw(M3, 10)", "cap_screw(M3, 8)"),
    ];
    let stops = [("-90deg, 0deg, -90deg", "-90deg, -60deg, -90deg")];
    for (what, lift, changes, gap) in [
        ("on the heads", "12mm", &[][..], Some("0.000mm")),
        ("over the heads", "12.3mm", &[], Some("0.300mm")),
        ("over sunk heads", "10.2mm", &sunk, Some("0.200mm")),
        ("before the heads", "10.5mm", &stops, None),
    ] {
        let (code, out) = assembly(&lever(lift, changes));
        assert_eq!(code, Some(0), "{what}: {out}");
        let told = out
            .lines()
            .find(|l| l.starts_with("  gap: `lever` / `ISO 4762 M3"));
        assert_eq!(told.is_some(), gap.is_some(), "{what}: {out}");
        if let (Some(told), Some(gap)) = (told, gap) {
            assert!(
                told.contains(&format!("smallest gap seen {gap}")),
                "{what}: {told}"
            );
        }
    }
}

/// Two M3 screws with a nut each under a base of 10 mm; what is glued under that has some `room` for each.
fn nuts(room: &str) -> String {
    format!(
        "struct Hole {{ d: Length }}
fn main() {{ process fdm; emit it(); }}
fn bar(d: Length, x: Length, from: Length, to: Length) -> Solid {{ return move(cylinder(d, to - from, datum_z()), x, 0mm, from); }}
fn slab(from: Length, to: Length) -> Solid {{ return move(box(50mm, 24mm, to - from), -25mm, -12mm, from); }}
fn room(x: Length) -> Solid {{ return {room}; }}
fn it() -> Part {{
    let base = cut(slab(-10mm, 0mm), fuse(bar(3.4mm, -12mm, -11mm, 1mm), bar(3.4mm, 12mm, -11mm, 1mm)));
    let lid = cut(slab(0mm, 4mm), fuse(bar(3.4mm, -12mm, -1mm, 5mm), bar(3.4mm, 12mm, -1mm, 5mm)));
    let back = cut(slab(-18mm, -10mm), fuse(room(-12mm), room(12mm)));
    glue(provide(base.low, Hole {{ d: 1mm }}, bar(1mm, 0mm, -10mm, -9mm)), provide(back.top, Hole {{ d: 1mm }}, bar(1mm, 0mm, -10mm, -9mm)));
    let one = bar(3mm, -12mm, 0mm, 1mm);
    let two = bar(3mm, 12mm, 0mm, 1mm);
    bolt(provide(base.a, Hole {{ d: 3mm }}, one), provide(lid.a, Hole {{ d: 3mm }}, one), cap_screw(M3, 16), hex_nut(M3));
    bolt(provide(base.b, Hole {{ d: 3mm }}, two), provide(lid.b, Hole {{ d: 3mm }}, two), cap_screw(M3, 16), hex_nut(M3));
    return assembly(base, lid, back);
}}
"
    )
}

// Value: protects=the nut of a located bolt that stands inside of another part is a collision (#543), and one that has a room there
// is none: a round one, a hexagonal one that is turned askew, a slot as wide as its flats; a round room between its flats (5.5 mm)
// and its corners (6.35 mm) is not decided; fails_when=the nut has no body, or is as round as its corners; why_new=no check saw
// the nut of a bolt with a locator; seam=none; no_claim=whether the nut gets there
#[test]
fn a_nut_needs_its_room_in_the_part_beside_it() {
    let hexagon = "move(rotate(extrude(regular_profile(6, 5.7mm), 6mm, datum_z()), 0, 0, 1, 17deg), x, 0mm, -15mm)";
    for (what, room, expected) in [
        ("a narrow hole", "bar(5mm, x, -15mm, -9mm)", 1),
        (
            "a low room",
            "fuse(bar(8mm, x, -11.5mm, -9mm), bar(4mm, x, -15mm, -9mm))",
            1,
        ),
        (
            "a hole between flats and corners",
            "bar(5.7mm, x, -15mm, -9mm)",
            3,
        ),
        ("a round room", "bar(8mm, x, -15mm, -9mm)", 0),
        ("a hexagon", hexagon, 0),
        (
            "a slot",
            "move(box(5.6mm, 16mm, 6mm), x - 2.8mm, -8mm, -15mm)",
            0,
        ),
    ] {
        let (code, out) = assembly(&nuts(room));
        assert_eq!(code, Some(expected), "{what}: {out}");
        let told = match expected {
            0 => "collision: 3 pair(s) clear, 0 colliding, 0 indeterminate",
            1 => "FAIL: the nut `ISO 4032 M3` on `base` / `back` (part #2)",
            _ => "INDETERMINATE: the nut `ISO 4032 M3-2` on `base` / `back` (part #2)",
        };
        assert!(out.contains(told), "{what}: {out}");
    }
}

/// Two M8 screws `apart`, each with a nut under a base of 10 mm. The nuts reach from there to 16.8 mm under its top: through a
/// block of the base down to 13.4 mm that has some `slot`, then through two plates that are glued under it, which part at 15 mm,
/// each with some room (`upper`, `lower`).
fn two_nuts(apart: f64, [slot, upper, lower]: [&str; 3]) -> String {
    let x = 0.5 * apart;
    format!(
        "struct Hole {{ d: Length }}
fn main() {{ process fdm; emit it(); }}
fn bar(d: Length, x: Length, from: Length, to: Length) -> Solid {{ return move(cylinder(d, to - from, datum_z()), x, 0mm, from); }}
fn slab(from: Length, to: Length) -> Solid {{ return move(box(80mm, 40mm, to - from), -40mm, -20mm, from); }}
fn both(d: Length, from: Length, to: Length) -> Solid {{ return fuse(bar(d, -{x}mm, from, to), bar(d, {x}mm, from, to)); }}
fn around(wide: Length, long: Length, from: Length, to: Length) -> Solid {{ return move(box(wide, long, to - from), -0.5 * wide, -0.5 * long, from); }}
fn it() -> Part {{
    let base = cut(fuse(slab(-10mm, 0mm), move(box(70mm, 40mm, 3.4mm), -35mm, -20mm, -13.4mm)), fuse(both(9mm, -14mm, 1mm), {slot}));
    let lid = cut(slab(0mm, 4mm), both(9mm, -1mm, 5mm));
    let back = cut(slab(-15mm, -10mm), fuse(around(71mm, 41mm, -13.4mm, -9mm), {upper}));
    let low = cut(slab(-20mm, -15mm), {lower});
    glue(provide(base.low, Hole {{ d: 1mm }}, bar(1mm, 38mm, -10mm, -9mm)), provide(back.top, Hole {{ d: 1mm }}, bar(1mm, 38mm, -10mm, -9mm)));
    glue(provide(back.low, Hole {{ d: 1mm }}, bar(1mm, 38mm, -15mm, -14mm)), provide(low.top, Hole {{ d: 1mm }}, bar(1mm, 38mm, -15mm, -14mm)));
    let one = bar(8mm, -{x}mm, 0mm, 1mm);
    let two = bar(8mm, {x}mm, 0mm, 1mm);
    bolt(provide(base.a, Hole {{ d: 8mm }}, one), provide(lid.a, Hole {{ d: 8mm }}, one), cap_screw(M8, 20), hex_nut(M8));
    bolt(provide(base.b, Hole {{ d: 8mm }}, two), provide(lid.b, Hole {{ d: 8mm }}, two), cap_screw(M8, 20), hex_nut(M8));
    return assembly(base, lid, back, low);
}}
"
    )
}

// Value: protects=a nut has one turn for everything that stands round it: two crossed slots as wide as its flats (one of them in its
// own part, too), and two nuts in one slot that turns their corners to each other, are not shown to have room for it, though each
// alone has; the same slots along each other, and two nuts that may turn their flats to each other, are clear; fails_when=a turn
// is looked for beside each neighbour by itself; why_new=it was; seam=none; no_claim=that no turn exists
#[test]
fn a_nut_has_one_turn_for_everything_round_it() {
    let (own, below, deep) = ("-14mm, -10mm", "-16mm, -13mm", "-21mm, -14mm");
    let along = |z: &str| format!("around(60mm, 13.1mm, {z})");
    let across = |z: &str| {
        let one = |x: &str| format!("move(around(13.1mm, 30mm, {z}), {x}, 0mm, 0mm)");
        format!("fuse({}, {})", one("-13mm"), one("13mm"))
    };
    let wide = |z: &str| format!("around(68mm, 32mm, {z})");
    let nut = "the nut `ISO 4032 M8` on `base`";
    let to_part = format!("{nut} / `low` (part #3)");
    let to_both = format!("{nut} / `back` (part #2) and `low` (part #3)");
    let to_nut = format!("{nut} / the nut `ISO 4032 M8-2` on `base` and `low` (part #3)");
    for (what, apart, rooms, expected) in [
        (
            "crossed below",
            26.0,
            [wide(own), along(below), across(deep)],
            Some(to_both),
        ),
        (
            "crossed with its part",
            26.0,
            [along(own), wide(below), across(deep)],
            Some(to_part),
        ),
        (
            "along each other",
            26.0,
            [along(own), along(below), along(deep)],
            None,
        ),
        (
            "corner to corner",
            13.5,
            [wide(own), wide(below), along(deep)],
            Some(to_nut),
        ),
        (
            "flat to flat",
            13.5,
            [wide(own), wide(below), wide(deep)],
            None,
        ),
    ] {
        let (code, out) = assembly(&two_nuts(apart, rooms.each_ref().map(String::as_str)));
        match expected {
            None => {
                let clear = "collision: 6 pair(s) clear, 0 colliding, 0 indeterminate";
                assert!(out.contains(clear), "{what}: {out}");
            }
            Some(told) => {
                assert_eq!(code, Some(3), "{what}: {out}");
                let told = format!("INDETERMINATE: {told}");
                assert!(out.contains(&told), "{what}: {out}");
                assert!(out.contains("no way to turn"), "{what}: {out}");
            }
        }
    }
}

// Value: protects=a nut on a part that a chain carries is swept with that part: 9.4 mm high it runs into a roof at 9.2 mm and passes
// one at 9.6 mm; fails_when=the nut has no body in a ride; why_new=rides saw screws and panel nuts only; seam=none; no_claim=the
// other collision of this design (the head under the arm)
#[test]
fn a_nut_in_a_ride_runs_into_the_roof() {
    let source = with(&fixture("mounting/bolted_chain.datum"), &[
        ("provide(body.hole, Hole { d: 3mm }, move(cylinder(3mm, 1mm, datum_z()), 38mm, 20mm, top + 4mm));",
         "provide(body.hole, Hole { d: 3mm }, move(rotate(cylinder(3mm, 1mm, datum_z()), 1, 0, 0, 180deg), 38mm, 20mm, top + 5mm));"),
        ("bolt(arm1.hole, pad1.hole, cap_screw(M3, 6));", "bolt(pad1.hole, arm1.hole, cap_screw(M3, 8), hex_nut(M3));"),
        ("cylinder(2.5mm, 9mm, datum_z()), 38mm, 20mm, top)", "cylinder(3.4mm, 9mm, datum_z()), 38mm, 20mm, top)"),
    ]);
    for (roof, hits) in [("9.2mm", true), ("9.6mm", false)] {
        let roof = with(
            &source,
            &[(
                "roof(top + 11mm - floor)",
                &format!("roof(top + {roof} - floor)"),
            )],
        );
        let (_, out) = run(&["simulate", "--motion"], &roof);
        assert!(out.contains("clearance: 117 pairs"), "{out}");
        assert_eq!(out.contains("COLLIDES: pad1 / cover"), hits, "{out}");
        assert!(!out.contains("UNDECIDED"), "{out}");
    }
}
