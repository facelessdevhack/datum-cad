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
        let all: Vec<_> = changes.iter().chain(&LOOSE).copied().collect();
        let (code, out) = assembly(&lever(lift, &all));
        assert_eq!(code, Some(0), "{what}, without a locator: {out}");
        // (Where it is is not known, so no gap to it is told.)
        assert!(!out.contains("gap: `lever` / `ISO"), "{what}: {out}");
    }
}

// Value: protects=a bolt that may be in one of three holes, of which the lever passes over two, is neither clear nor hit;
// fails_when=one place speaks for all, or a hole that nobody looked at is left out; why_new=where such a bolt is was asked by the
// order alone; seam=none; no_claim=the wording of the places
#[test]
fn a_bolt_that_is_hit_in_some_of_its_places_is_undecided() {
    let third = |hole: &str| -> Vec<(String, String)> {
        // (Out of the lever's reach, in the corner of base and lid.)
        [
            ("both(2.5mm, -4mm, 6mm)", "2.5mm", "-4mm, 6mm"),
            ("both(3.4mm, 4mm, 10mm)", "3.4mm", "4mm, 10mm"),
        ]
        .map(|(from, d, z)| {
            (
                from.into(),
                format!("fuse({from}, drill({d}, {hole}, {z}))"),
            )
        })
        .to_vec()
    };
    let wide = |s: &str| {
        with(
            s,
            &[
                (
                    "box(48mm, 30mm, 10mm), -10mm, -15mm",
                    "box(48mm, 62mm, 10mm), -10mm, -15mm",
                ),
                (
                    "box(16mm, 26mm, 4mm), 20mm, -13mm",
                    "box(16mm, 58mm, 4mm), 20mm, -13mm",
                ),
            ],
        )
    };
    let holes = third("30mm, 40mm");
    let holes: Vec<_> = holes
        .iter()
        .map(|(a, b)| (a.as_str(), b.as_str()))
        .collect();
    let all: Vec<_> = holes.iter().chain(&LOOSE).copied().collect();
    let (code, out) = assembly(&wide(&lever("10.5mm", &all)));
    let undecided = "INDETERMINATE: `lever` / `lid` — `ISO 4762 M3x10` on `lid` may be in one of several places";
    assert!(out.contains(undecided), "{out}");
    assert!(out.contains("(30, 40)"), "{out}");
    assert_ne!(code, Some(0), "{out}");
}

/// Numbers that look random and are the same on every machine.
struct Numbers(u64);

impl Numbers {
    fn next(&mut self, from: f64, to: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        let part = (self.0 >> 11) as f64 / (1u64 << 53) as f64;
        ((from + (to - from) * part) * 100.0).round() / 100.0
    }
}

// Value: protects=of eight screws strewn round a post, each with its head at one of three heights, exactly those are told that the
// lever meets: the test reckons with a circle of 5.5 mm and a rectangle that turns; fails_when=a head is swept in the wrong place,
// as wide or as high as it is not, or with the pose of the wrong part; why_new=the expected answer does not come from datum;
// seam=none; no_claim=screws that the lever grazes by less than 0.15 mm (they are strewn anew)
#[test]
fn exactly_the_screws_that_a_circle_and_a_rectangle_say_are_met() {
    let mut machines = 0;
    for seed in 1..200 {
        let mut n = Numbers(0x9e37_79b9_7f4a_7c15 ^ (seed * 7919));
        let (long, wide) = (n.next(30.0, 42.0), n.next(6.0, 14.0));
        let from = n.next(-150.0, 0.0);
        let to = from + n.next(60.0, 140.0);
        // How near the lever comes to a point, and whether that is told from the width of a head.
        let nearest = |x: f64, y: f64| -> f64 {
            let steps = (0..=4000).map(|k| (from + (to - from) * k as f64 / 4000.0).to_radians());
            let gap = steps.map(|a| {
                let (u, v) = (x * a.cos() + y * a.sin(), y * a.cos() - x * a.sin());
                let beside = [(-8.0 - u).max(u - long), v.abs() - 0.5 * wide];
                beside[0].max(0.0).hypot(beside[1].max(0.0))
            });
            gap.fold(f64::INFINITY, f64::min)
        };
        let mut screws: Vec<(f64, f64, f64)> = Vec::new();
        while screws.len() < 8 {
            let (x, y) = (n.next(-46.0, 46.0), n.next(-46.0, 46.0));
            let sunk = [0.0, 1.0, 2.0][screws.len() % 3];
            let is_free = |(a, b, _): &(f64, f64, f64)| (a - x).hypot(b - y) > 9.0;
            let grazed = (nearest(x, y) - 2.75).abs() < 0.15;
            if x.hypot(y) > 14.0 && !grazed && screws.iter().all(is_free) {
                screws.push((x, y, sunk));
            }
        }
        // The lid ends at 9 mm, a head is 3 mm high, and the lever begins at 10.5 mm.
        let is_met = |(x, y, sunk): &(f64, f64, f64)| 12.0 - sunk > 10.5 && nearest(*x, *y) < 2.75;
        let met: Vec<usize> = (0..screws.len()).filter(|&i| is_met(&screws[i])).collect();
        // (One in which the lever meets some and misses others.)
        if !(2..=5).contains(&met.len()) || machines == 2 {
            continue;
        }
        machines += 1;
        let mut drills = [String::new(), String::new()];
        let mut bolts = String::new();
        for (i, (x, y, sunk)) in screws.iter().enumerate() {
            drills[0] += &format!(", drill(2.5mm, {x}mm, {y}mm, -4mm, 6mm)");
            drills[1] += &format!(", drill(3.4mm, {x}mm, {y}mm, 4mm, 10mm)");
            if *sunk > 0.0 {
                drills[1] += &format!(", drill(6.5mm, {x}mm, {y}mm, {}mm, 10mm)", 9.0 - sunk);
            }
            let hole = |part: &str| {
                format!(
                    "provide({part}.s{i}, Hole {{ d: 3mm }}, drill(3mm, {x}mm, {y}mm, 5mm, 6mm))"
                )
            };
            bolts += &format!(
                "    bolt({}, {}, cap_screw(M3, 8));\n",
                hole("base"),
                hole("lid")
            );
        }
        let own = fixture("hardware/lever_over_screws.datum");
        let start = own.find("    let one = ").expect("the bolts");
        let end = own.find("    // What keeps").expect("their end");
        let source = with(
            &format!("{}{bolts}{}", &own[..start], &own[end..]),
            &[
                (
                    "box(48mm, 30mm, 10mm), -10mm, -15mm",
                    "box(100mm, 100mm, 10mm), -50mm, -50mm",
                ),
                (
                    "both(2.5mm, -4mm, 6mm)",
                    &format!("fuse(drill(2mm, 0mm, 0mm, -6mm, -5mm){})", drills[0]),
                ),
                (
                    "box(16mm, 26mm, 4mm), 20mm, -13mm",
                    "box(100mm, 100mm, 4mm), -50mm, -50mm",
                ),
                (
                    "both(3.4mm, 4mm, 10mm)",
                    &format!("fuse(drill(16mm, 0mm, 0mm, 4mm, 10mm){})", drills[1]),
                ),
                (
                    "box(42mm, 14mm, 4mm), -8mm, -7mm",
                    &format!(
                        "box({}mm, {wide}mm, 4mm), -8mm, -{}mm",
                        8.0 + long,
                        0.5 * wide
                    ),
                ),
                (
                    "-90deg, 0deg, -90deg",
                    &format!("{from}deg, {to}deg, {from}deg"),
                ),
            ],
        );
        let (_, out) = assembly(&source);
        let told = out.lines().find(|l| l.contains("motion of pivot"));
        let told = told.unwrap_or_else(|| panic!("{out}"));
        let line = out
            .lines()
            .find(|l| l.starts_with("  FAIL: `lever` / `lid`"));
        assert_eq!(told.starts_with("FAIL"), line.is_some(), "{seed}: {told}");
        assert!(!told.starts_with("INDETERMINATE"), "{seed}: {told}");
        let line = line.unwrap_or_default();
        let named = |i: usize| match i {
            0 => "`ISO 4762 M3x8`".to_string(),
            _ => format!("`ISO 4762 M3x8-{}`", i + 1),
        };
        let more = line
            .split("; and ")
            .nth(1)
            .and_then(|t| t.split(' ').next()?.parse().ok());
        let named: Vec<usize> = (0..screws.len())
            .filter(|&i| line.contains(&named(i)))
            .collect();
        assert_eq!(
            named.len() + more.unwrap_or(0),
            met.len(),
            "{seed}: {met:?}: {line}"
        );
        assert!(
            named.iter().all(|i| met.contains(i)),
            "{seed}: {met:?}: {line}"
        );
    }
    assert_eq!(machines, 2);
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
