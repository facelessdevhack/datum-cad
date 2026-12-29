//! The screws of a machine in the motion check (`datum_core::motion_check`), on the real kernel: which of them a lever meets.

use datum_core::assembly::build_graph_for;
use datum_core::discharge::Status;
use datum_core::motion_check::{check_motion_in_view, PairMotion, Sweep};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

const LEVER: &str = include_str!("../../datum-cli/tests/fixtures/hardware/lever_over_screws.datum");

/// The lever's bolts without a locator.
const LOOSE: [(&str, &str); 2] = [
    ("d: 3mm }, one)", "d: 3mm })"),
    ("d: 3mm }, two)", "d: 3mm })"),
];

/// `source` with each of these texts, which it has to have, replaced.
fn with(source: &str, changes: &[(&str, &str)]) -> String {
    let mut out = source.to_string();
    for (from, to) in changes {
        assert!(out.contains(from), "no `{from}`");
        out = out.replace(from, to);
    }
    out
}

fn lever(lift: &str, changes: &[(&str, &str)]) -> String {
    let lift = format!("emit rig({lift});");
    with(&with(LEVER, &[("emit rig(10.5mm);", &lift)]), changes)
}

/// The one sweep of the machine.
fn swept(source: &str) -> Sweep {
    let result = compile(source);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let root = result
        .emits
        .iter()
        .find_map(|e| e.shape)
        .expect("a machine");
    let mut design = result.design.expect("a design").scoped_to(root);
    let graph = build_graph_for(&design, root);
    // (How high the plates of a stack are, where nothing says it.)
    let graphs = std::slice::from_ref(&graph);
    datum_core::stack_height::measure(&mut design, graphs, &mut OcctBackend::new());
    let check = datum_core::mechanism::check_view(&design);
    let report = check_motion_in_view(&check, &design, &graph, &mut OcctBackend::new());
    assert_eq!(report.error, None);
    let [sweep] = &report.sweeps[..] else {
        panic!("{} sweeps", report.sweeps.len());
    };
    sweep.clone()
}

fn hit(sweep: &Sweep) -> Vec<&PairMotion> {
    let all = sweep.pairs.iter();
    all.filter(|p| p.status == Status::Fail).collect()
}

// Value: protects=a lever that misses the heads passes also where the bolts have no locator: on the heads as on two pads, and one
// that stops beside the lid, over the room in which the bolts are looked for but not over them; fails_when=what meets that room is
// told as a collision with the bolt; why_new=the first sweep is of that room; seam=none; no_claim=bolts whose holes are not found
#[test]
fn bolts_without_a_locator_are_missed_where_the_lever_does_not_reach_them() {
    // One bolt in one hole: then the place that it has is known for certain once it is looked for.
    let alone = [
        ("return fuse(drill(d, 28mm, -8mm, from, to), drill(d, 28mm, 8mm, from, to));", "return drill(d, 28mm, -8mm, from, to);"),
        ("    bolt(provide(base.two, Hole { d: 3mm }, two), provide(lid.two, Hole { d: 3mm }, two), cap_screw(M3, 10));\n", ""),
    ];
    let stops = [("-90deg, 0deg, -90deg", "-90deg, -42deg, -90deg")];
    let alone: Vec<_> = stops
        .iter()
        .chain(&alone)
        .chain(&LOOSE[..1])
        .copied()
        .collect();
    let both: Vec<_> = stops.iter().chain(&LOOSE).copied().collect();
    for (lift, changes) in [("12mm", &LOOSE[..]), ("10.5mm", &both), ("10.5mm", &alone)] {
        let sweep = swept(&lever(lift, changes));
        assert_eq!(sweep.status(), Status::Pass, "{lift}: {:?}", sweep.pairs);
        // (Where they are is not known, so no gap to them is told.)
        assert_eq!(sweep.fitted_gaps, [], "{lift}");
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
    let sweep = swept(&wide(&lever("10.5mm", &all)));
    assert_eq!(sweep.status(), Status::Indeterminate);
    let open = sweep.pairs.iter().find(|p| p.status != Status::Pass);
    let detail = &open.expect("an open pair").detail;
    assert!(
        detail.contains("`ISO 4762 M3x10` on `lid` may be in one of several places"),
        "{detail}"
    );
    assert!(detail.contains("(30, 40)"), "{detail}");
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
        if !(2..=5).contains(&met.len()) || machines == 4 {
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
        let own = LEVER.to_string();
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
        let sweep = swept(&source);
        assert_eq!(sweep.status(), Status::Fail, "{seed}: {met:?}");
        let [pair] = &hit(&sweep)[..] else {
            panic!("{seed}: {:?}", sweep.pairs);
        };
        let line = &pair.detail;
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
    assert_eq!(machines, 4);
}
