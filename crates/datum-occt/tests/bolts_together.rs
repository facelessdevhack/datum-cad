//! Bolts without a locator, at every place they may be in and beside each other: against hand geometry of an M3 cap screw
//! (head 5.5 mm wide and 3 mm high, tool 7.5 mm) through a lid from z = 0 up into a base below it.

mod common;

use common::bolts::{design, ordered, Random};
use common::orders::{says, Says, BOLTS, COLLIDE};
use datum_core::accessibility::check_accessibility;
use datum_core::assembly::{build_graph, solve};
use datum_core::assembly_export::plan_assembly_export;
use datum_core::geom::{AssemblyStepItem, GeometryBackend};
use datum_core::insertion::InsertionOrder;
use datum_occt::OcctBackend;
use Says::{NotFound, NotMeasured, Ordered};

type Point = [f64; 2];

const A: Point = [12.0, 0.0];
const B: Point = [-12.0, 0.0];

/// A round hole (diameter, from, to).
fn round([x, y]: Point, [d, from, to]: [f64; 3]) -> String {
    format!("move(bar({d}mm, {from}mm, {to}mm), {x}mm, {y}mm, 0mm)")
}

/// A square one, so wide.
fn square([x, y]: Point, [wide, from, to]: [f64; 3]) -> String {
    let [left, front, high] = [x - 0.5 * wide, y - 0.5 * wide, to - from];
    format!("move(box({wide}mm, {wide}mm, {high}mm), {left}mm, {front}mm, {from}mm)")
}

fn plate([from, to]: [f64; 2], holes: &[String]) -> String {
    let whole = format!("plate(60mm, {from}mm, {to}mm)");
    let less = |made, hole: &String| format!("cut({made}, {hole})");
    holes.iter().fold(whole, less)
}

/// A machine of a base and a lid (5 mm thick), other parts, and M3x12 between those two.
struct Machine {
    base: String,
    lid: String,
    others: Vec<(&'static str, String)>,
    /// Each with a locator there, or with none.
    bolts: Vec<Option<Point>>,
    /// So many of them, the first ones, are M3x10.
    short: usize,
    /// Whether another part is glued on with locators: then the order is searched along the mates.
    along_the_mates: bool,
}

/// One with these holes, square ones of which the first goes through and the others do not.
fn machine(holes: &[Point], bolts: usize) -> Machine {
    let thread = |(k, at): (usize, &Point)| {
        let from = if k == 0 { -21.0 } else { -10.0 };
        square(*at, [2.6, from, 1.0])
    };
    let base: Vec<String> = holes.iter().enumerate().map(thread).collect();
    let lid: Vec<String> = holes
        .iter()
        .map(|at| square(*at, [3.4, -1.0, 6.0]))
        .collect();
    Machine {
        base: plate([-20.0, 0.0], &base),
        lid: plate([0.0, 5.0], &lid),
        others: Vec::new(),
        bolts: vec![None; bolts],
        short: 0,
        along_the_mates: false,
    }
}

impl Machine {
    fn with(mut self, name: &'static str, part: String) -> Machine {
        self.others.push((name, part));
        self
    }

    fn at(mut self, bolts: &[Option<Point>]) -> Machine {
        self.bolts = bolts.to_vec();
        self
    }

    fn along_the_mates(mut self) -> Machine {
        self.along_the_mates = true;
        self
    }

    fn body(&self) -> String {
        let mut body = format!("let base = {}; let lid = {};\n", self.base, self.lid);
        let mut names = vec!["base", "lid"];
        for (name, part) in &self.others {
            body += &format!("let {name} = {part};\n");
            names.push(name);
        }
        for (k, bolt) in self.bolts.iter().enumerate() {
            let by = bolt.map(|at| format!(", {}", round(at, [3.0, 0.0, 1.0])));
            let by = by.unwrap_or_default();
            let long = if k < self.short { 10 } else { 12 };
            body += &format!(
                "bolt(provide(base.h{k}, Hole {{ d: 3mm }}{by}), provide(lid.h{k}, Hole {{ d: 3mm }}{by}), cap_screw(M3, {long}));\n"
            );
        }
        if self.along_the_mates {
            let spot = round([25.0, 25.0], [3.0, -20.0, -19.0]);
            body += &format!(
                "let foot = plate(60mm, -30mm, -20mm); let spot = {spot};
                 glue(provide(foot.g, Hole {{ d: 3mm }}, spot), provide(base.g, Hole {{ d: 3mm }}, spot));\n"
            );
            names.push("foot");
        }
        body + &format!("return assembly({});", names.join(", "))
    }
}

/// The outcome of the order, and that it is told with all of these words.
fn is(machine: &Machine, outcome: Says, words: &[&str]) -> InsertionOrder {
    let body = machine.body();
    let order = ordered(&body);
    assert_eq!(says(&order), outcome, "{body}\n{}", order.detail);
    for word in words {
        assert!(order.detail.contains(word), "{word:?}: {}", order.detail);
    }
    order
}

/// From 0.5 mm over the lid on, where the heads are (5 to 8 mm), with these round openings.
fn cover(openings: &[(Point, f64)]) -> String {
    let opening = |(at, d): &(Point, f64)| round(*at, [*d, 4.0, 10.0]);
    let openings: Vec<String> = openings.iter().map(opening).collect();
    plate([5.5, 9.0], &openings)
}

// Value: protects=the head and the tool of a bolt without a locator are looked for at every place it may be in: a cover
// over all of them refuses it, one over some leaves it undecided and says which, one over none lets it in, as each does
// with a locator; fails_when=they are looked for on the stack's axis, where there is no hole (#327); why_new=#327; seam=the
// parts are hand geometry; no_claim=slots
#[test]
fn a_cover_is_looked_for_at_every_hole() {
    let axis = ([0.0; 2], 9.0);
    for along in [false, true] {
        let one = |cover: String| {
            let made = machine(&[A, B], 1).with("cover", cover);
            if along {
                made.along_the_mates()
            } else {
                made
            }
        };
        let order = is(
            &one(cover(&[axis])),
            COLLIDE,
            &["`cover` (part #2) is in the way"],
        );
        assert_eq!(order.stuck_hardware[0].blocker, Some(2));
        let some = one(cover(&[axis, (A, 9.0)]));
        let words = ["(12, 0)", "(-12, 0)", "give both its interfaces a locator"];
        is(&some, NotMeasured, &words);
        is(&one(cover(&[(A, 9.0), (B, 9.0)])), Ordered, &[]);
        // (A part between them, which is in the way of no hole.)
        is(&one(square([0.0; 2], [6.0, 5.0, 40.0])), Ordered, &[]);
    }
    for (at, outcome) in [(A, Ordered), (B, COLLIDE)] {
        let made = machine(&[A, B], 1).with("cover", cover(&[axis, (A, 9.0)]));
        is(&made.at(&[Some(at)]), outcome, &[]);
    }
    // (Two covers, one over each.)
    let half = |x: f64| format!("move(box(20mm, 60mm, 3.5mm), {x}mm, -30mm, 5.5mm)");
    let both = machine(&[A, B], 1)
        .with("right", half(2.0))
        .with("left", half(-22.0));
    let of_each = "proven: wherever `ISO 4762 M3x12` is in the finished assembly, it collides \
                   with `left` (part #3) at (-12, 0) mm (x, y) and with `right` (part #2) at (12, 0) mm (x, y)";
    is(&both, COLLIDE, &[of_each]);
}

// Value: protects=each bolt needs a hole of its own, and one that takes it for good: more bolts than holes are refused with
// their names and the holes, also where a cover leaves too few, or a bolt with a locator is in one; as many as there are
// holes go in; fails_when=bolts without a locator are not compared with each other (#333); why_new=#333; seam=the parts are
// hand geometry; no_claim=nuts
#[test]
fn each_bolt_needs_a_hole_of_its_own() {
    for along in [false, true] {
        let made = |holes: &[Point], bolts: usize| {
            let made = machine(holes, bolts);
            if along {
                made.along_the_mates()
            } else {
                made
            }
        };
        for bolts in [1, 2] {
            is(&made(&[A, B], bolts), Ordered, &[]);
        }
        let order = is(
            &made(&[A, B], 3),
            BOLTS,
            &[
                "`ISO 4762 M3x12`, `ISO 4762 M3x12-2` and `ISO 4762 M3x12-3` cannot all",
                "only 2 places",
                "(-12, 0) and (12, 0) mm",
            ],
        );
        assert_eq!(order.stuck_hardware.len(), 3);
        is(
            &made(&[A], 2),
            BOLTS,
            &["cannot both be put in: there is only one place for them, at (12, 0) mm"],
        );
        // (Where a cover is over one hole of two, one of the bolts stands in it, whichever that is.)
        let one_open = || cover(&[(A, 9.0)]);
        let proven = "proven: `ISO 4762 M3x12` and `ISO 4762 M3x12-2` cannot both be put in: there is only one \
                      place for them, at (12, 0) mm (x, y), for in the finished assembly they collide with `cover` \
                      (part #2) at (-12, 0) mm (x, y)";
        let order = is(
            &made(&[A, B], 2).with("cover", one_open()),
            COLLIDE,
            &[proven],
        );
        assert_eq!(order.hopeless_hardware.len(), 2);
        // (And over one of three, both may be in the others.)
        let three = made(&[A, B, [0.0, 12.0]], 2);
        let two_open = cover(&[(A, 9.0), ([0.0, 12.0], 9.0)]);
        is(&three.with("cover", two_open), NotMeasured, &[]);
    }
    // (A strip on the lid is bolted through one of the holes, with locators: the bolt of the lid is in the other one.)
    let strip = |holes: &[Point]| {
        let made = plate(
            [5.0, 8.0],
            &[
                round(A, [3.4, 4.0, 9.0]),
                round([-24.0, 0.0], [45.0, 4.0, 9.0]),
            ],
        );
        let on = round(A, [3.0, 0.0, 1.0]);
        let body = machine(holes, 1).with("strip", made).body();
        let (body, end) = body.split_once("return").expect("a body");
        format!(
            "{body} bolt(provide(base.s, Hole {{ d: 3mm }}, {on}), provide(strip.s, Hole {{ d: 3mm }}, {on}), \
             cap_screw(M3, 16));\nreturn{end}"
        )
    };
    let order = ordered(&strip(&[A, B]));
    assert!(order.is_ordered(), "{}", order.detail);
    let order = ordered(&strip(&[A]));
    assert_eq!(says(&order), BOLTS, "{}", order.detail);
    let both = "`ISO 4762 M3x12` and `ISO 4762 M3x16` cannot both be put in";
    assert!(order.detail.contains(both), "{}", order.detail);
}

// Value: protects=the search with springs asks the same of bolts without a locator: each in a hole of its own, all of
// those free; fails_when=it takes them all to be in the first hole, or on the axis; why_new=found by reading; seam=the parts
// are hand geometry; no_claim=a spring over the holes
#[test]
fn beside_a_spring_it_is_the_same() {
    let beside = |made: Machine| {
        let body = made.body();
        let (parts, end) = body.split_once("return assembly(").expect("a body");
        let names = end.split_once(')').expect("its parts").0;
        let mark = "bar(1mm, 0mm, 1mm)";
        format!(
            "{parts}
    let pin = move(cylinder(13mm, 34mm, datum_z()), 112mm, 12mm, 4mm);
    let stand = fuse(move(box(48mm, 24mm, 4mm), 100mm, 0mm, 0mm), move(box(8mm, 24mm, 32mm), 140mm, 0mm, 4mm), pin);
    let bore = move(cylinder(13.6mm, 5mm, datum_z()), 112mm, 12mm, 36mm);
    let cap = cut(move(box(48mm, 24mm, 4mm), 100mm, 0mm, 36mm), bore);
    let on = move({mark}, 144mm, 12mm, 36mm);
    let by = move({mark}, 101mm, 1mm, 0mm);
    glue(provide(stand.deck, Hole {{ d: 1mm }}, on), provide(cap.deck, Hole {{ d: 1mm }}, on));
    glue(provide(base.by, Hole {{ d: 1mm }}, by), provide(stand.by, Hole {{ d: 1mm }}, by));
    let seat = provide(stand.seat, Hole {{ d: 18mm }}, pin);
    let end = provide(cap.end, Hole {{ d: 18mm }}, bore);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(seat, end, coil, spring_rod(provide(stand.rod, Hole {{ d: 13mm }}, pin), 0.7mm));
    return assembly({names}, stand, cap);"
        )
    };
    let outcome = |made: Machine| says(&ordered(&beside(made)));
    assert_eq!(outcome(machine(&[A, B], 2)), Ordered);
    assert_eq!(outcome(machine(&[A, B], 3)), BOLTS);
    let covered = machine(&[A, B], 1).with("cover", cover(&[([0.0; 2], 9.0)]));
    assert_ne!(outcome(covered), Ordered);
    let one_open = machine(&[A, B], 2).with("cover", cover(&[(A, 9.0)]));
    assert_eq!(outcome(one_open), COLLIDE);
}

// Value: protects=heads that are nearer to each other than they are wide do not both fit, in two holes or along a slot;
// fails_when=places are counted, and not what fits beside each other; why_new=found by reading; seam=the parts are hand
// geometry; no_claim=nuts under the base
#[test]
fn heads_need_room_beside_each_other() {
    for (apart, outcome) in [(5.4, BOLTS), (5.6, Ordered)] {
        let near = [A, [A[0] - apart, 0.0]];
        is(&machine(&near, 2), outcome, &[]);
    }
    // (The middle of a slot so long is the way of a bolt from end to end.)
    let slot = |wide: f64, long: f64, from: f64, to: f64| {
        let box_long = long + wide;
        let [left, front, high] = [-0.5 * box_long, -0.5 * wide, to - from];
        format!("move(box({box_long}mm, {wide}mm, {high}mm), {left}mm, {front}mm, {from}mm)")
    };
    let along = |long: f64, bolts: usize| {
        let mut made = machine(&[], bolts);
        made.base = plate([-20.0, 0.0], &[slot(2.6, long, -15.0, 1.0)]);
        made.lid = plate([0.0, 5.0], &[slot(3.4, long, -1.0, 6.0)]);
        made
    };
    is(&along(12.0, 2), Ordered, &[]);
    is(&along(12.0, 3), Ordered, &[]);
    is(&along(12.0, 5), BOLTS, &["cannot all be put in"]);
}

// Value: protects=the shank of a bolt without a locator is in the way of a part it is not screwed into; fails_when=only its
// head and tool are looked at; why_new=found by reading; seam=the parts are hand geometry; no_claim=its own two parts
#[test]
fn a_tip_meets_the_part_below() {
    let made = |deep: f64| {
        let mut made = machine(&[A], 1);
        made.base = plate([-5.0, 0.0], &[round(A, [2.5, -6.0, 1.0])]);
        let floor = plate([-20.0, -5.0], &[round(A, [4.0, -5.0 - deep, -4.0])]);
        made.with("floor", floor)
            .body()
            .replace("assembly(base, lid, floor)", "assembly(floor, base, lid)")
    };
    // (It ends 7 mm below the lid: 2 mm in the floor.)
    let order = ordered(&made(2.5));
    assert!(order.is_ordered(), "{}", order.detail);
    // (2 mm³ of its core for each half millimetre: more than that is a proof.)
    for (deep, outcome) in [(1.5, NotFound), (0.5, COLLIDE)] {
        let order = ordered(&made(deep));
        assert_eq!(says(&order), outcome, "{}", order.detail);
        let shank = "`floor` (part #0) is in the way of its shank";
        assert!(order.detail.contains(shank), "{}", order.detail);
    }
}

// Value: protects=a bolt without a locator into the place the machine stands in comes down past all of that, at every hole
// it may be in and in both searches; fails_when=one hole is asked, or the place only as high as the tool is long;
// why_new=found when the two rules met; seam=the parts are hand geometry; no_claim=a way in from the side
#[test]
fn it_comes_down_past_the_place_at_every_hole() {
    let hood = |[from, to]: [f64; 2], along: bool| {
        let Machine { base, lid, .. } = machine(&[A, B], 1);
        let (tag, name) = match along {
            true => (
                "let tag = move(box(4mm, 4mm, 4mm), 20mm, 20mm, 5mm); let on = move(at, 22mm, 22mm, 5mm);
                 glue(provide(foot.t, Hole { d: 1mm }, on), provide(tag.t, Hole { d: 1mm }, on));",
                ", tag",
            ),
            false => ("", ""),
        };
        let wide = to - from;
        ordered(&format!(
            "let foot = {lid}; let table = reference({base});
             let hood = reference(move(box({wide}mm, 60mm, 5mm), {from}mm, -30mm, 300mm)); {tag}
             bolt(provide(table.h, Hole {{ d: 3mm }}), provide(foot.h, Hole {{ d: 3mm }}), cap_screw(M3, 12));
             place(table); place(hood);
             return assembly(foot, table, hood{name});"
        ))
    };
    for along in [false, true] {
        for (over, outcome) in [
            ([-30.0, 30.0], NotFound),
            ([2.0, 30.0], NotMeasured),
            ([-5.0, 5.0], Ordered),
        ] {
            let order = hood(over, along);
            assert_eq!(says(&order), outcome, "{over:?} {along}: {}", order.detail);
        }
    }
}

// Value: protects=a part over a bolt in the finished machine is warned about, also where that is so at one of its holes;
// fails_when=the finished machine is scanned on the stack's axis; why_new=#327; seam=the parts are hand geometry;
// no_claim=how the part came to be there
#[test]
fn a_later_cover_is_told() {
    // (It is over the heads, so they are put in before it.)
    let over = |openings: &[Point]| {
        let openings: Vec<String> = openings
            .iter()
            .map(|at| round(*at, [9.0, 7.0, 13.0]))
            .collect();
        machine(&[A, B], 1).with("cover", plate([8.5, 12.0], &openings))
    };
    let cases: [(&[Point], usize, &str); 3] = [
        (
            &[[0.0; 2]],
            1,
            "is covered by `cover` (part #2), which goes in later",
        ),
        (
            &[A],
            1,
            "may be in several holes, and at some of them is covered by `cover`",
        ),
        (&[A, B], 0, ""),
    ];
    for (openings, count, says) in cases {
        let body = over(openings).body();
        let order = ordered(&body);
        assert!(order.is_ordered(), "{}", order.detail);
        let d = design(&body);
        let g = build_graph(&d);
        let mut report = check_accessibility(&d, &g, &solve(&d, &g), &mut OcctBackend::new());
        let told = report.judge_in_order(&d, &g, &order);
        assert_eq!((told.len(), report.reachable()), (count, 1), "{told:?}");
        assert!(told.iter().all(|w| w.message.contains(says)), "{told:?}");
    }
}

/// Where the bolts of `body` are drawn, seen from above.
fn drawn(body: &str) -> Vec<Point> {
    let d = design(body);
    let (g, mut b) = (build_graph(&d), OcctBackend::new());
    let plan = plan_assembly_export(&d, &g, &solve(&d, &g), &mut b).expect("a plan");
    let screws = plan.items.iter().filter(|i| i.name.starts_with("ISO 4762"));
    let middle = |i: &AssemblyStepItem| {
        let at = b.measure_bbox_tight(i.handle).expect("a box");
        [0, 1].map(|k| (0.5 * (at.min[k] + at.max[k]) * 1e3).round() / 1e3)
    };
    screws.map(middle).collect()
}

// Value: protects=the assembled STEP has each of several bolts without a locator in a hole of its own; fails_when=all of
// them are drawn in the first one; why_new=#333; seam=the parts are hand geometry; no_claim=holes that differ
#[test]
fn each_bolt_is_drawn_in_a_hole_of_its_own() {
    let round_ones = |holes: &[Point], bolts: usize| {
        let mut made = machine(holes, bolts);
        let of = |hole: [f64; 3]| holes.iter().map(|at| round(*at, hole)).collect::<Vec<_>>();
        made.base = plate([-20.0, 0.0], &of([2.5, -15.0, 1.0]));
        made.lid = plate([0.0, 5.0], &of([3.4, -1.0, 6.0]));
        drawn(&made.body())
    };
    assert_eq!(round_ones(&[A, B], 1), [B]);
    assert_eq!(round_ones(&[A, B], 2), [B, A]);
    let middle = [0.0; 2];
    assert_eq!(round_ones(&[A, middle, B], 3), [B, middle, A]);
}

/// Every way to put the bolts `left` into holes of their own, `taken` being in others: whether each comes to one that is
/// open.
fn ways(open: &[bool], left: usize, taken: &mut Vec<usize>, found: &mut Vec<bool>) {
    if left == 0 {
        found.push(taken.iter().all(|&hole| open[hole]));
        return;
    }
    for hole in 0..open.len() {
        if !taken.contains(&hole) {
            taken.push(hole);
            ways(open, left - 1, taken, found);
            taken.pop();
        }
    }
}

// Value: protects=what is said of several bolts in several holes under a cover with openings is what trying all ways to put
// them in says: an order when each way has one, proven to be none when no way has, else undecided; fails_when=bolts are judged one by one,
// or a hole is forgotten; why_new=#327 and #333 were found one design at a time; seam=the right answer is worked out here;
// no_claim=heads that touch, slots
#[test]
fn many_bolts_in_many_holes_are_as_all_ways_to_put_them_in() {
    let corners = [[15.0, 15.0], [-15.0, 15.0], [15.0, -15.0], [-15.0, -15.0]];
    let mut random = Random(0x327_0333);
    let mut met = std::collections::BTreeMap::new();
    let cases: Vec<(Machine, Says)> = (0..40)
        .map(|_| {
            let first = random.below(4) as usize;
            let count = 1 + random.below(4) as usize;
            let holes: Vec<Point> = (0..count).map(|k| corners[(first + k) % 4]).collect();
            // (As wide as the tool, just as the head, or none.)
            let wide = |random: &mut Random| random.of(&[9.0, 6.0, 0.0]);
            let openings: Vec<(Point, f64)> =
                holes.iter().map(|at| (*at, wide(&mut random))).collect();
            let open: Vec<bool> = openings.iter().map(|(_, d)| *d > 0.0).collect();
            let mut cut: Vec<(Point, f64)> =
                openings.into_iter().filter(|(_, d)| *d > 0.0).collect();
            if random.below(2) == 0 {
                cut.push(([0.0; 2], 9.0));
            }
            let bolts = 1 + random.below(4) as usize;
            let mut made = machine(&holes, bolts).with("cover", cover(&cut));
            made.short = random.below(1 + bolts as u64) as usize;
            let mut found = Vec::new();
            ways(&open, bolts, &mut Vec::new(), &mut found);
            let right = match (found.contains(&true), found.contains(&false)) {
                (true, false) => Ordered,
                (true, true) => NotMeasured,
                (false, _) if bolts > holes.len() => BOLTS,
                (false, _) => COLLIDE,
            };
            *met.entry(format!("{right:?}")).or_insert(0) += 1;
            let along = random.below(3) == 0;
            (if along { made.along_the_mates() } else { made }, right)
        })
        .collect();
    assert_eq!(met.len(), 4, "{met:?}");
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some((made, right)) = cases.get(i) else {
                    return;
                };
                let order = ordered(&made.body());
                assert_eq!(says(&order), *right, "{}\n{}", made.body(), order.detail);
            });
        }
    });
}

fn block([x0, y0, z0]: [f64; 3], [x1, y1, z1]: [f64; 3]) -> String {
    let [w, l, h] = [x1 - x0, y1 - y0, z1 - z0];
    format!("move(box({w}mm, {l}mm, {h}mm), {x0}mm, {y0}mm, {z0}mm)")
}

fn less(whole: String, holes: &[String]) -> String {
    let each = |made, hole: &String| format!("cut({made}, {hole})");
    holes.iter().fold(whole, each)
}

/// These parts, the first one the ground, with these bolts.
fn built(parts: &[(&str, String)], bolts: &str) -> String {
    let lets = parts.iter().map(|(n, made)| format!("let {n} = {made};\n"));
    let names: Vec<&str> = parts.iter().map(|p| p.0).collect();
    let lets: String = lets.collect();
    format!("{lets}{bolts}return assembly({});", names.join(", "))
}

/// Bolt `k` between `into` and `under`.
fn bolt_k(k: usize, [into, under]: [&str; 2], screw: &str) -> String {
    format!(
        "bolt(provide({into}.h{k}, Hole {{ d: 3mm }}), provide({under}.h{k}, Hole {{ d: 3mm }}), {screw});\n"
    )
}

fn is_told(body: &str, outcome: Says, words: &[&str]) {
    let order = ordered(body);
    assert_eq!(says(&order), outcome, "{body}\n{}", order.detail);
    for word in words {
        assert!(order.detail.contains(word), "{word:?}: {}", order.detail);
    }
}

/// A base with a square tapped hole at [`A`] and [`B`] each, so deep, and its lid.
fn two_holes(deep: [f64; 2]) -> [(&'static str, String); 2] {
    let tapped = [
        square(A, [2.6, -deep[0], 1.0]),
        square(B, [2.6, -deep[1], 1.0]),
    ];
    let through = [A, B].map(|at| square(at, [3.4, -1.0, 6.0]));
    [
        ("base", plate([-20.0, 0.0], &tapped)),
        ("lid", plate([0.0, 5.0], &through)),
    ]
}

// Value: protects=a slot with more places than are listed leaves the bolt undecided, with the reason; fails_when=the list
// that is not complete is looked into and datum panics; why_new=second reader; seam=hand geometry; no_claim=other limits
#[test]
fn a_list_of_places_that_is_not_complete_is_no_crash() {
    let holes = |wide: [f64; 2], from: f64, to: f64| {
        let [small, slot] = wide;
        vec![
            round(A, [small, from, to]),
            round(B, [small, from, to]),
            block([30.0, -0.5 * slot, from], [630.0, 0.5 * slot, to]),
        ]
    };
    let flat = |from: f64, to: f64| block([-20.0, -30.0, from], [660.0, 30.0, to]);
    let parts = [
        (
            "base",
            less(flat(-20.0, 0.0), &holes([2.5, 2.5], -10.0, 1.0)),
        ),
        ("lid", less(flat(0.0, 5.0), &holes([3.4, 3.4], -1.0, 6.0))),
        ("cover", flat(5.5, 9.0)),
    ];
    let body = built(&parts, &bolt_k(0, ["base", "lid"], "cap_screw(M3, 12)"));
    is_told(&body, NotMeasured, &["there are more than 400 of them"]);
}

// Value: protects=a part that goes on over the head of a bolt has to go past its washer, too; fails_when=only the head is
// asked, and a ring that ends in the washer counts as put on; why_new=second reader; seam=hand geometry; no_claim=nuts
#[test]
fn a_part_goes_past_the_washer_too() {
    let [base, lid] = two_holes([21.0, 10.0]);
    let ring = less(round(A, [10.0, 5.0, 5.4]), &[round(A, [6.0, 4.0, 7.0])]);
    let parts = [base, lid, ("ring", ring)];
    let screw = "cap_screw(M3, 12), plain_washer(M3)";
    let body = built(&parts, &bolt_k(0, ["base", "lid"], screw));
    is_told(&body, NotMeasured, &["(12, 0)", "(-12, 0)"]);
}

// Value: protects=the nut of a bolt needs room under the part it is screwed into; fails_when=a plate that stands where the
// nut is does not count, as only shank, washer and head are bodies; why_new=second reader; seam=hand geometry;
// no_claim=bolts with a locator, the corners of the nut
#[test]
fn the_nut_of_a_bolt_needs_room() {
    let through = |wide: f64| {
        let back = less(
            "plate(60mm, -10mm, -4mm)".to_string(),
            &[round(A, [wide, -11.0, -3.0])],
        );
        let clear = |from: f64| [square(A, [3.4, from - 1.0, from + 6.0])];
        let parts = [
            ("back", back),
            ("base", plate([-4.0, 0.0], &clear(-4.0))),
            ("lid", plate([0.0, 5.0], &clear(0.0))),
        ];
        let screw = "cap_screw(M3, 12), hex_nut(M3)";
        built(&parts, &bolt_k(0, ["base", "lid"], screw))
    };
    // (Not proven: in two holes that are wider than its thread its line may be 1.5 mm off.)
    is_told(
        &through(4.0),
        NotFound,
        &["`back` (part #0) is in the way of its nut"],
    );
    is_told(&through(12.0), Ordered, &[]);
}

// Value: protects=the nut of a bolt with a locator that stands in a third part is a proof, too, where no order is found;
// fails_when=only screws and washers are read; why_new=#600; seam=hand geometry, and a ring under a head that is stuck
// without a proof; no_claim=a bolt without a locator (`the_nut_of_a_bolt_needs_room`), slots, an order that is found past
// the nut (the collision check tells of that one).
#[test]
fn the_nut_of_a_bolt_with_a_locator_in_a_third_part_is_proven() {
    let under = |wide: f64| {
        const POST: Point = [45.0, 0.0];
        let back = less(
            "plate(120mm, -10mm, -4mm)".to_string(),
            &[round(A, [wide, -11.0, -3.0])],
        );
        let [post, head] = [[10.0, -5.0, 26.0], [13.0, 26.0, 32.0]].map(|bar| round(POST, bar));
        let clear = |from: f64| [round(A, [3.4, from - 1.0, from + 6.0])];
        let hole = square(POST, [10.6, -5.0, 2.0]);
        let parts = [
            ("back", format!("fuse({back}, {post}, {head})")),
            ("base", plate([-4.0, 0.0], &clear(-4.0))),
            ("lid", plate([0.0, 5.0], &clear(0.0))),
            ("ring", less(round(POST, [24.0, -4.0, 1.0]), &[hole])),
        ];
        let at = |[x, y]: Point, z: f64| round([x, y], [3.0, z, z + 1.0]);
        let glued = |k: usize, by: &str, spot: Point, z: f64| {
            let spot = at(spot, z);
            format!("glue(provide(back.g{k}, Hole {{ d: 3mm }}, {spot}), provide({by}.f{k}, Hole {{ d: 3mm }}, {spot}));\n")
        };
        let bolt = format!(
            "bolt(provide(base.h, Hole {{ d: 3mm }}, {0}), provide(lid.h, Hole {{ d: 3mm }}, {0}), cap_screw(M3, 12), hex_nut(M3));\n",
            at(A, 0.0)
        );
        let glue = [
            glued(0, "base", [25.0, 25.0], -4.0),
            glued(1, "lid", [25.0, 25.0], 0.0),
            glued(2, "ring", [55.0, 0.0], -4.0),
        ];
        built(&parts, &(glue.concat() + &bolt))
    };
    let proven =
        "proven: the nut `ISO 4032 M3` on `base` and `back` (part #0) collide where they stand";
    is_told(&under(4.0), COLLIDE, &[proven]);
    let order = ordered(&under(12.0));
    assert_eq!(says(&order), NotFound, "{}", order.detail);
}

// Value: protects=too few places are told also where nobody knows about other bolts, in either order of the source;
// fails_when=the first group of bolts that is undecided ends the search; why_new=second reader; seam=hand geometry;
// no_claim=more than two groups
#[test]
fn too_few_places_count_before_an_undecided_pair() {
    let two = [[-2.7, 0.0], [2.7, 0.0]];
    let flat = |from: f64, to: f64, x: [f64; 2]| block([x[0], -20.0, from], [x[1], 20.0, to]);
    let clear = |from: f64| two.map(|at| round(at, [3.4, from - 1.0, from + 6.0]));
    let parts = [
        ("base", less(flat(-4.0, 0.0, [-20.0, 20.0]), &clear(-4.0))),
        ("lid", less(flat(0.0, 5.0, [-20.0, 20.0]), &clear(0.0))),
        (
            "other",
            less(
                flat(-20.0, 0.0, [40.0, 80.0]),
                &[square([60.0, 0.0], [2.6, -10.0, 1.0])],
            ),
        ),
        (
            "top",
            less(
                flat(0.0, 5.0, [40.0, 80.0]),
                &[square([60.0, 0.0], [3.4, -1.0, 6.0])],
            ),
        ),
    ];
    let nutted = [0, 1].map(|k| bolt_k(k, ["base", "lid"], "cap_screw(M3, 12), hex_nut(M3)"));
    let tapped = [0, 1].map(|k| bolt_k(k, ["other", "top"], "cap_screw(M3, 12)"));
    for bolts in [[&nutted, &tapped], [&tapped, &nutted]] {
        let bolts: String = bolts.iter().flat_map(|b| b.iter().cloned()).collect();
        is_told(
            &built(&parts, &bolts),
            BOLTS,
            &["there is only one place for them, at (60, 0)"],
        );
    }
}

// Value: protects=what a bolt reaches is asked of the places left for it, not of one a bolt with a locator has;
// fails_when=the short hole, which is taken, keeps the bolt undecided; why_new=second reader; seam=hand geometry;
// no_claim=two loose bolts
#[test]
fn a_taken_hole_says_nothing_of_the_reach() {
    let [base, lid] = two_holes([5.5, 10.0]);
    let tab = less(
        block([6.0, -6.0, 5.0], [18.0, 6.0, 6.0]),
        &[square(A, [3.4, 4.0, 7.0])],
    );
    let spot = round(A, [3.0, 0.0, 1.0]);
    let located = format!(
        "bolt(provide(base.t, Hole {{ d: 3mm }}, {spot}), provide(tab.t, Hole {{ d: 3mm }}, {spot}), cap_screw(M3, 10));\n"
    );
    let bolts = bolt_k(0, ["base", "lid"], "cap_screw(M3, 12)") + &located;
    is_told(&built(&[base, lid, ("tab", tab)], &bolts), Ordered, &[]);
}

// Value: protects=the assembled STEP draws bolts where they fit beside each other; fails_when=the first one takes a hole
// that leaves none for the second, which is then drawn inside it; why_new=second reader; seam=hand geometry; no_claim=bolts
// of other parts
#[test]
fn bolts_are_drawn_where_they_fit_beside_each_other() {
    let spots = [[10.0, 0.0], [14.0, -3.0], [14.0, 3.0]];
    let holes = |d: f64, from: f64, to: f64| spots.map(|at| round(at, [d, from, to]));
    let parts = [
        ("base", plate([-20.0, 0.0], &holes(2.5, -10.0, 1.0))),
        ("lid", plate([0.0, 5.0], &holes(3.4, -1.0, 6.0))),
    ];
    let bolts = [0, 1].map(|k| bolt_k(k, ["base", "lid"], "cap_screw(M3, 12)"));
    assert_eq!(drawn(&built(&parts, &bolts.concat())), [spots[1], spots[2]]);
}

// Value: protects=a bolt no part comes near is judged in one of its holes, also where they differ and it is drawn on the
// stack's axis; fails_when=the body on the axis, which stands in another part, is judged and the design refused;
// why_new=random check; seam=hand geometry; no_claim=where it is drawn
#[test]
fn a_bolt_is_not_judged_where_it_has_no_hole() {
    let spot = round(A, [3.0, 0.0, 1.0]);
    let aside = |x: [f64; 2], from: f64, to: f64| block([x[0], -30.0, from], [x[1], 30.0, to]);
    let deep = [
        ([115.0, 15.0], 15.0),
        ([115.0, -15.0], 12.0),
        ([85.0, -15.0], 15.0),
    ];
    let tapped = deep.map(|(at, d)| square(at, [2.6, -d, 1.0]));
    let through = deep.map(|(at, _)| square(at, [3.4, -1.0, 6.0]));
    let parts = [
        ("base", plate([-20.0, 0.0], &[square(A, [2.6, -15.0, 1.0])])),
        ("lid", plate([0.0, 5.0], &[square(A, [3.4, -1.0, 6.0])])),
        (
            "tab",
            less(
                block([6.0, -6.0, 5.0], [18.0, 6.0, 6.0]),
                &[square(A, [3.4, 4.0, 7.0])],
            ),
        ),
        ("other", less(aside([70.0, 130.0], -20.0, 0.0), &tapped)),
        ("top", less(aside([70.0, 130.0], 0.0, 5.0), &through)),
    ];
    let located = format!(
        "bolt(provide(base.t, Hole {{ d: 3mm }}, {spot}), provide(tab.t, Hole {{ d: 3mm }}, {spot}), cap_screw(M3, 12));\n"
    );
    let bolts = located + &bolt_k(0, ["other", "top"], "cap_screw(M3, 12)");
    is_told(&built(&parts, &bolts), Ordered, &[]);
}
