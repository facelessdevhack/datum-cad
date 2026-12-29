//! What is fixed to a part with a printed screw thread turns with it: nobody knows at which angle that ends (LANGUAGE.md
//! 9.5, `datum_core::mechanism::turning`). On the real kernel: what a part takes up in a turn against bodies of revolution worked
//! out by hand, and machines whose right answer is known from circles and boxes round the axis of the thread. Their knob is 30 mm
//! wide and 8 mm high, its axis at x = 40 mm.

use datum_core::assembly::{build_graph_for, loose_parts, solve, AssemblyGraph, Transform};
use datum_core::assembly_collision::{check_collisions_in_view, PairFilter};
use datum_core::discharge::discharge_with_check_view;
use datum_core::discharge::Status::{self, Fail, Indeterminate, Pass};
use datum_core::geom::{lower_with_placements_with_warnings, placement_of, GeometryBackend};
use datum_core::insertion::{solve_order, solve_order_with_search, OrderOutcome, OrderSearch};
use datum_core::ir::Design;
use datum_core::mechanism::{check_view, place, retention_view};
use datum_core::motion_check::check_motion_in_view;
use datum_core::pipeline::compile;
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;
use std::f64::consts::PI;

/// A design with one machine.
struct Machine {
    design: Design,
    graph: AssemblyGraph,
}

impl Machine {
    fn of(source: &str) -> Machine {
        let result = compile(source);
        assert!(result.accepted(), "{:?}\n{source}", result.diagnostics);
        let root = result.emits.iter().find_map(|e| e.shape);
        let root = root.expect("a machine");
        let design = result.design.expect("a design").scoped_to(root);
        let graph = build_graph_for(&design, root);
        Machine { design, graph }
    }

    /// What the collision check says of the pairs that are not clear, hardware included.
    fn collisions(&self) -> Vec<(Status, String)> {
        let (view, backend) = (check_view(&self.design), &mut OcctBackend::new());
        let all = PairFilter::BoundingBox;
        let report = check_collisions_in_view(&view, &self.design, &self.graph, backend, all);
        let pairs = report.pairs.iter();
        let pairs = pairs.map(|p| (p.status, format!("#{} / #{}: {}", p.a, p.b, p.detail)));
        let bolts = report.bolts.iter();
        let bolts = bolts.map(|b| {
            (
                b.status,
                format!("{} / {}: {}", b.names[0], b.names[1], b.detail),
            )
        });
        pairs.chain(bolts).filter(|p| p.0 != Pass).collect()
    }

    /// The same of the motion check.
    fn hits(&self) -> Vec<(Status, String)> {
        let (view, backend) = (check_view(&self.design), &mut OcctBackend::new());
        let report = check_motion_in_view(&view, &self.design, &self.graph, backend);
        assert_eq!(report.error, None);
        assert!(!report.sweeps.is_empty(), "nothing moves");
        let pairs = report.sweeps.into_iter().flat_map(|s| s.pairs);
        pairs
            .map(|p| (p.status, p.detail))
            .filter(|p| p.0 != Pass)
            .collect()
    }

    fn goes_together(&self) -> bool {
        let view = check_view(&self.design);
        let solved = solve(&view, &self.graph);
        let order = solve_order(&view, &self.graph, &solved, &mut OcctBackend::new());
        order.outcome == OrderOutcome::Ordered
    }

    /// The claims of what may come off its pin that are not proven.
    fn loose(&self) -> Vec<(Status, String)> {
        let (view, solved) = (
            retention_view(&self.design),
            solve(&self.design, &self.graph),
        );
        let claims = loose_parts(&self.design, &self.graph, &solved);
        let backend = &mut OcctBackend::new();
        let report = prove_retention(&view, &self.graph, &solved, &claims, backend);
        assert!(!report.results.is_empty(), "nothing is asked");
        let results = report.results.into_iter();
        results
            .map(|r| (r.status, r.detail))
            .filter(|r| r.0 != Pass)
            .collect()
    }
}

const TURNED: &str = "at some angle of";

/// That one of these is a failure at some angle of the screw, told with all of `words`.
#[track_caller]
fn meets(told: &[(Status, String)], words: &[&str]) {
    let is_it = |(status, text): &(Status, String)| {
        *status == Fail && text.contains(TURNED) && words.iter().all(|w| text.contains(w))
    };
    assert!(told.iter().any(is_it), "{words:?}: {told:#?}");
}

#[track_caller]
fn passes(source: &str) {
    let machine = Machine::of(source);
    assert_eq!(machine.collisions(), [], "{source}");
    assert!(machine.goes_together(), "{source}");
}

/// A knob on a plate, its axis through the origin, with a tag glued to it.
fn tagged(tag: &str) -> String {
    format!(
        "struct Pin {{ d: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let hole = rotate(printed_thread_hole(10mm, 2mm, 9mm), 1, 0, 0, 180deg);
    let base = cut(move(box(90mm, 90mm, 12mm), -45mm, -45mm, -12mm), hole);
    let thread = rotate(printed_thread(10mm, 2mm, 8mm), 1, 0, 0, 180deg);
    let knob = fuse(cylinder(40mm, 8mm, z), thread);
    screw(hole, thread);
    let tag = {tag};
    let at = move(cylinder(1mm, 1mm, z), 9mm, 0mm, 8mm);
    glue(provide(knob.at, Pin {{ d: 1mm }}, at), provide(tag.at, Pin {{ d: 1mm }}, at));
    emit assembly(base, knob, tag);
}}
"
    )
}

/// The volumes (mm³) of the tag as it is drawn and of all that it takes up; it is within that at every angle.
fn volumes(tag: &str) -> [f64; 2] {
    let source = tagged(tag);
    let machine = Machine::of(&source);
    let (design, graph) = (check_view(&machine.design), machine.graph);
    let backend = &mut OcctBackend::new();
    let lowered = lower_with_placements_with_warnings(&design, backend).expect("it builds");
    assert!(lowered.untraced.is_empty(), "{:?}", lowered.untraced);
    let round = placement_of(&lowered.placements, graph.parts[2].shape).expect("the tag");
    let [to_knob, to_base] = [1, 0].map(|m| lowered.standing.to(2, m));
    assert_eq!(to_base, None, "to the base it is all that it takes up");
    let drawn = to_knob.expect("to the knob it is as it is drawn");
    let own = backend.volume(drawn).expect("a volume");
    for turn in 0..23 {
        let turn = Transform::rotation(0.0, 0.0, 1.0, 0.7 + 2.0 * PI * f64::from(turn) / 23.0);
        let turned = place(backend, drawn, &turn.expect("a turn")).expect("a pose");
        let inside = backend.common_volume(turned, round).expect("a volume");
        assert!(
            (inside - own).abs() < 1e-3 * own,
            "{tag}: {inside} of {own} mm³ are in it"
        );
    }
    [own, backend.volume(round).expect("a volume")]
}

// Value: protects=what a tag takes up is the ring between its nearest and its farthest point: that of a box and of a disc beside the
// axis exactly, with a bore on the axis and a room under a lid kept empty, and never less than the tag at any angle; of round,
// slanted and patterned bodies not much more than that; fails_when=a slice misses a face, a hollow is filled or a solid one emptied;
// why_new=only parts made of cylinders and boxes were turned, by what they are built from; seam=none; no_claim=bodies without a mesh
#[test]
fn a_part_that_goes_round_takes_up_the_ring_between_its_nearest_and_farthest_point() {
    let ring = |near: f64, far: f64, high: f64| PI * (far * far - near * near) * high;
    let exact = [
        ("move(box(8mm, 8mm, 3mm), 6mm, -4mm, 8mm)", ring(6.0, 14f64.hypot(4.0), 3.0)),
        ("move(cylinder(6mm, 5mm, z), 12mm, 0mm, 8mm)", ring(9.0, 15.0, 5.0)),
        ("cut(move(cylinder(30mm, 4mm, z), 0mm, 0mm, 8mm), move(cylinder(14mm, 6mm, z), 0mm, 0mm, 7mm))", ring(7.0, 15.0, 4.0)),
        // (A cap: 2 mm of lid over 6 mm of wall.)
        ("cut(move(cylinder(30mm, 8mm, z), 0mm, 0mm, 8mm), move(cylinder(26mm, 6mm, z), 0mm, 0mm, 8mm))", ring(13.0, 15.0, 6.0) + ring(0.0, 15.0, 2.0)),
        // (Two steps of one body, the upper one farther out.)
        ("fuse(move(box(4mm, 4mm, 5mm), 8mm, -2mm, 8mm), move(box(8mm, 4mm, 2mm), 8mm, -2mm, 13mm))", ring(8.0, 12f64.hypot(2.0), 5.0) + ring(8.0, 16f64.hypot(2.0), 2.0)),
    ];
    for (tag, by_hand) in exact {
        let [_, round] = volumes(tag);
        assert!(
            (round - by_hand).abs() < 5e-3 * by_hand,
            "{tag}: {round} mm³, by hand {by_hand}"
        );
    }
    // A torus; the frustum of a tilted rod has no such formula: a ring of its box's height is an upper bound.
    let near = [
        ("move(sphere(6mm), 11mm, 0mm, 10mm)", 2.0 * PI * PI * 11.0 * 9.0),
        ("fuse(move(cylinder(20mm, 3mm, z), 0mm, 0mm, 8mm), move(circular_pattern(move(box(3mm, 3mm, 3mm), -1.5mm, -1.5mm, 0mm), 6, 11mm, z), 0mm, 0mm, 8mm))", ring(0.0, 12.5f64.hypot(1.5), 3.0)),
    ];
    for (tag, by_hand) in near {
        let [_, round] = volumes(tag);
        assert!(
            round > by_hand * 0.999 && round < by_hand * 1.2,
            "{tag}: {round} mm³, by hand {by_hand}"
        );
    }
    let [own, round] =
        volumes("move(rotate(cylinder(4mm, 12mm, z), 0, 1, 0, 50deg), 6mm, 0mm, 8mm)");
    assert!(
        own < round && round < ring(0.0, 18.0, 13.0),
        "{own} {round}"
    );
}

const HEAD: &str = "struct Pin { d: Length }
fn bar(d: Length, x: Length, y: Length, from: Length, to: Length) -> Solid { return move(cylinder(d, to - from, datum_z()), x, y, from); }
fn down(s: Solid) -> Solid { return rotate(s, 1, 0, 0, 180deg); }
fn main() { process fdm; emit it(); }
fn it() -> Part {
    let hole = move(down(printed_thread_hole(10mm, 2mm, 9mm)), 40mm, 0mm, 0mm);
    let thread = move(down(printed_thread(10mm, 2mm, 8mm)), 40mm, 0mm, 0mm);
";
const PLATE: &str = "move(box(140mm, 90mm, 12mm), -20mm, -45mm, -12mm)";
const POST: &str = "bar(8mm, 0mm, 0mm, -1mm, 30mm)";
const KNOB: &str =
    "    let knob = fuse(bar(30mm, 40mm, 0mm, 0mm, 8mm), thread);\n    screw(hole, thread);\n";
/// From 6 to 14.6 mm from the axis, 8 to 11 mm high.
const TAG: &str = "    let tag = move(box(8mm, 8mm, 3mm), 46mm, -4mm, 8mm);\n";

/// The plate with these fused to it and the hole for the knob.
fn plate(with: &[&str]) -> String {
    let all = [&[PLATE], with].concat().join(", ");
    let body = if with.is_empty() {
        PLATE.to_string()
    } else {
        format!("fuse({all})")
    };
    format!("    let base = cut({body}, hole);\n")
}

/// `a` and `b` glued to each other at `[x, y, z]` (mm).
fn glued(a: &str, b: &str, [x, y, z]: [f64; 3]) -> String {
    let (name, to) = (format!("g_{a}_{b}"), z + 1.0);
    format!(
        "    let {name} = bar(1mm, {x:?}mm, {y:?}mm, {z:?}mm, {to:?}mm);
    glue(provide({a}.{name}, Pin {{ d: 1mm }}, {name}), provide({b}.{name}, Pin {{ d: 1mm }}, {name}));\n"
    )
}

/// `b` bolted to `a` from above, each of the M3 at `[x, y]` with its seat at the height `z` (mm).
fn bolted(a: &str, b: &str, at: &[[f64; 2]], z: f64, length: u32) -> String {
    let one = |(k, [x, y]): (usize, &[f64; 2])| {
        let name = format!("s_{a}_{b}_{k}");
        format!(
            "    let {name} = bar(3mm, {x:?}mm, {y:?}mm, {z:?}mm, {:?}mm);
    bolt(provide({a}.{name}, Pin {{ d: 3mm }}, {name}), provide({b}.{name}, Pin {{ d: 3mm }}, {name}), cap_screw(M3, {length}));\n",
            z + 1.0
        )
    };
    at.iter().enumerate().map(one).collect()
}

/// A lever on the post that sweeps to and fro toward the knob with the radius `reach` (mm), 9.5 to 14.5 mm high.
fn lever(reach: u32) -> String {
    let long = reach + 6;
    let own = format!(
        "    let lever = cut(move(box({long}mm, 12mm, 5mm), -6mm, -6mm, 9.5mm), bar(8.6mm, 0mm, 0mm, 5mm, 20mm));
    pivot(provide(base.pin, Pin {{ d: 8mm }}, bar(8mm, 0mm, 0mm, 9.5mm, 14.5mm)), provide(lever.bore, Pin {{ d: 8.6mm }}, bar(8.6mm, 0mm, 0mm, 9.5mm, 14.5mm)), -20deg, 20deg, 20deg);
    let shoe = cut(bar(12mm, 0mm, 0mm, 0mm, 9.3mm), bar(8mm, 0mm, 0mm, -1mm, 20mm));
    let stop = cut(bar(14mm, 0mm, 0mm, 14.7mm, 32mm), bar(8mm, 0mm, 0mm, 5mm, 30mm));\n"
    );
    own + &glued("base", "shoe", [0.0; 3]) + &glued("base", "stop", [0.0, 0.0, 30.0])
}

fn machine(parts: &[String], members: &str) -> String {
    format!(
        "{HEAD}{}    return assembly({members});\n}}\n",
        parts.concat()
    )
}

const RIG: &str = "lever, shoe, stop";

/// The knob, first of `on_it`, with something on it, under a lever of this reach.
fn under_the_lever(on_it: &[String], members: &str, reach: u32) -> String {
    let parts = [&[plate(&[POST])], on_it, &[lever(reach)]].concat();
    machine(&parts, &format!("base, knob, {members}, {RIG}"))
}

fn tag() -> [String; 3] {
    [
        KNOB.to_string(),
        TAG.to_string(),
        glued("knob", "tag", [47.0, 0.0, 8.0]),
    ]
}

// Value: protects=a tag glued to a knob that the lever misses as it is drawn, and hits when the knob ends half a turn further, is
// no machine that passes (#597); a round cap is judged by its rim, which is the same at every angle; fails_when=only the part with
// the thread is taken round; why_new=what is on that part was not asked for; seam=none; no_claim=which angle is told
#[test]
fn a_lever_meets_what_is_glued_to_a_knob_at_some_angle_of_it() {
    let hits = |on: &[String], name, reach| Machine::of(&under_the_lever(on, name, reach)).hits();
    meets(&hits(&tag(), "tag", 34), &["`tag`", "`lever`"]);
    // The tag gets as near to the post as 40 - 14.6 mm, the cap 30 mm.
    assert_eq!(hits(&tag(), "tag", 22), []);
    let cap = [
        KNOB.to_string(),
        "    let cap = bar(20mm, 40mm, 0mm, 8mm, 11mm);
"
        .to_string(),
        glued("knob", "cap", [40.0, 0.0, 8.0]),
    ];
    let hit = hits(&cap, "cap", 32);
    assert!(
        matches!(&hit[..], [(Fail, text)] if text.contains("`cap` and `lever`")),
        "{hit:#?}"
    );
    assert_eq!(hits(&cap, "cap", 28), []);
}

/// The knob with holes for two M3 at these places, under a cap of this shape.
fn capped(at: &[[f64; 2]], cap: &str, length: u32) -> String {
    let holes = |d: &str, from: &str, to: &str| {
        let one = |[x, y]: &[f64; 2]| format!("bar({d}, {x:?}mm, {y:?}mm, {from}, {to})");
        at.iter().map(one).collect::<Vec<_>>().join(", ")
    };
    let (tight, wide) = (holes("2.5mm", "1mm", "9mm"), holes("3.4mm", "7mm", "14mm"));
    format!(
        "    let knob = cut(fuse(bar(30mm, 40mm, 0mm, 0mm, 8mm), thread), fuse({tight}));
    screw(hole, thread);
    let cap = cut({cap}, fuse({wide}));\n"
    ) + &bolted("knob", "cap", at, 8.0, length)
}

const TWO: [[f64; 2]; 2] = [[49.0, 0.0], [31.0, 0.0]];
const DISC: &str = "bar(26mm, 40mm, 0mm, 8mm, 11mm)";

// Value: protects=a cap bolted to a knob has its holes where the bolts are, however the knob is turned (#592), also over a stone
// in a pocket of the knob, and beside a wall that neither the cap nor the heads reach; fails_when=the bolt is judged against all
// that the knob takes up in a turn, which has no holes; why_new=no design had anything bolted to a part with a thread; seam=none;
// no_claim=the order of the steps
#[test]
fn a_cap_is_bolted_to_a_knob_as_both_are_drawn() {
    let wall = "move(box(20mm, 6mm, 31mm), 30mm, 32mm, -1mm)";
    for with in [&[][..], &[wall]] {
        passes(&machine(
            &[plate(with), capped(&TWO, DISC, 8)],
            "base, knob, cap",
        ));
    }
    let pocket = "    let block = move(box(6mm, 6mm, 5mm), 37mm, 6mm, 4mm);
    let stone = move(box(6mm, 6mm, 4mm), 37mm, 6mm, 4mm);
    let at = bar(1mm, 40mm, 9mm, 4mm, 5mm);\n";
    let nest =
        "    nest(provide(knob.n, Pin { d: 1mm }, at), provide(stone.n, Pin { d: 1mm }, at));\n";
    let own = capped(&TWO, DISC, 8).replace("8mm), thread), fuse(", "8mm), thread), fuse(block, ");
    let stone = [plate(&[]), pocket.to_string(), own, nest.to_string()];
    let stone = machine(&stone, "base, knob, stone, cap");
    passes(&stone);
    // What a requirement measures between them is as they are drawn, too.
    let asked = "    let all = union(knob, stone, cap);
    obligation(interference(knob, stone) <= 0.0, fdm);
    obligation(interference(all) <= 0.0, fdm);
    return assembly(";
    let result = compile(&stone.replace("    return assembly(", asked));
    let (design, options) = (result.design.expect("a design"), Default::default());
    let report = discharge_with_check_view(&design, &mut OcctBackend::new(), &options);
    let told: Vec<_> = report
        .results
        .iter()
        .map(|r| (r.status, &r.detail))
        .collect();
    assert!(
        told.len() == 2 && told.iter().all(|r| r.0 == Pass),
        "{told:#?}"
    );
}

// Value: protects=the head of a bolt on a knob goes round with that: a lever that misses it as it is drawn runs into it, and one
// that ends before its circle passes; fails_when=the hardware stays where it is drawn; why_new=the hardware in a sweep was asked
// for with its part, and that alone was turned; seam=none; no_claim=nuts and washers (they are bodies of the same list)
#[test]
fn a_lever_meets_the_heads_of_the_bolts_on_a_knob_at_some_angle_of_it() {
    // (The plate ends 9 mm high, the heads at 12 mm, their far sides 13.7 mm from the axis.)
    let low = "move(box(10mm, 14mm, 1mm), 44mm, -4mm, 8mm)";
    let bolts = [[51.0, 0.0], [47.0, 7.0]];
    let on = |reach| under_the_lever(&[capped(&bolts, low, 6)], "cap", reach);
    meets(
        &Machine::of(&on(34)).hits(),
        &["`ISO 4762 M3x6", "on `cap`", "`lever`"],
    );
    assert_eq!(Machine::of(&on(22)).hits(), []);
    assert!(Machine::of(&on(22)).goes_together());
    // An arm of the base over the plate, on the other side of the knob: its end is so far from the axis.
    let arm = |far: f64| {
        let x = 40.0 - far - 6.0;
        let parts = [
            plate(&[]),
            capped(&bolts, low, 6),
            format!("    let arm = move(box(6mm, 8mm, 5mm), {x:?}mm, -4mm, 9.5mm);\n"),
            glued("base", "arm", [x + 1.0, 0.0, 9.5]),
        ];
        Machine::of(&machine(&parts, "base, knob, cap, arm")).collisions()
    };
    meets(&arm(13.2), &["`ISO 4762 M3x6", "on `cap`", "`arm`"]);
    assert_eq!(arm(14.0), []);
}

// Value: protects=two bodies that are in no one's way as they are drawn and meet at another angle collide: a wing beside a wall, a
// foot under a leg beside a post, a hexagon whose corner is wider than its flat, tags on two knobs side by side; and with a little
// more room each of them passes; fails_when=the collision check has the drawn pose alone, or a bound so loose that it refuses the
// second ones; why_new=see above; seam=none; no_claim=bodies whose outline changes along the axis
#[test]
fn what_is_fixed_to_a_screw_is_clear_only_if_it_is_so_at_every_angle() {
    let collisions = |source: &str| Machine::of(source).collisions();
    let wall = |gap: f64| format!("move(box(20mm, 6mm, 31mm), 30mm, {gap:?}mm, -1mm)");
    // (Its far corners are 20.1 mm from the axis.)
    let wing = "    let wing = move(box(40mm, 4mm, 10mm), 20mm, -2mm, 8mm);\n".to_string()
        + &glued("knob", "wing", [40.0, 0.0, 8.0]);
    let beside = |gap| {
        machine(
            &[plate(&[&wall(gap)]), KNOB.into(), wing.clone()],
            "base, knob, wing",
        )
    };
    meets(&collisions(&beside(17.0)), &["#0 / #2"]);
    passes(&beside(20.4));
    // (17 mm over its flats, one toward the wall, and 19.63 mm over its corners.)
    let nut = "    let rod = fuse(bar(10mm, 40mm, 0mm, 0mm, 15mm), thread);
    screw(hole, thread);
    let nut = move(rotate(extrude(regular_profile(6, 17mm), 8mm, datum_z()), 0, 0, 1, 30deg), 40mm, 0mm, 15mm);\n"
        .to_string() + &glued("rod", "nut", [40.0, 0.0, 15.0]);
    let beside = |gap| machine(&[plate(&[&wall(gap)]), nut.clone()], "base, rod, nut");
    meets(&collisions(&beside(9.2)), &["#0 / #2"]);
    passes(&beside(10.0));
    // (Under a plate; the corners of the foot are 21.5 mm from the axis, the post is 8 mm thick.)
    let foot = |post: f64| {
        let parts = format!("    let up = printed_thread_hole(10mm, 2mm, 9mm);
    let base = cut(fuse(move(box(80mm, 80mm, 12mm), -40mm, -40mm, 0mm), bar(8mm, 0mm, {post:?}mm, -45mm, 1mm)), up);
    let own = printed_thread(10mm, 2mm, 8mm);
    let leg = fuse(bar(14mm, 0mm, 0mm, -35mm, 0mm), own);
    screw(up, own);
    let foot = move(box(40mm, 16mm, 4mm), -20mm, -8mm, -39mm);\n");
        machine(
            &[parts, glued("leg", "foot", [0.0, 0.0, -36.0])],
            "base, leg, foot",
        )
    };
    meets(&collisions(&foot(18.0)), &["#0 / #2"]);
    passes(&foot(26.0));
    // (Each tag goes out to 18.4 mm from its own axis.)
    let two = |far: f64| {
        let x = 40.0 + far;
        let parts = format!(
            "    let hole2 = move(down(printed_thread_hole(10mm, 2mm, 9mm)), {x:?}mm, 0mm, 0mm);
    let base = cut({PLATE}, fuse(hole, hole2));
{KNOB}    let thread2 = move(down(printed_thread(10mm, 2mm, 8mm)), {x:?}mm, 0mm, 0mm);
    let other = fuse(bar(30mm, {x:?}mm, 0mm, 0mm, 8mm), thread2);
    screw(hole2, thread2);
    let tag = move(box(8mm, 8mm, 3mm), 36mm, 10mm, 8mm);
    let tab = move(box(8mm, 8mm, 3mm), {:?}mm, -18mm, 8mm);\n",
            x - 4.0
        );
        let on = [
            glued("knob", "tag", [40.0, 12.0, 8.0]),
            glued("other", "tab", [x, -12.0, 8.0]),
        ];
        machine(&[parts, on.concat()], "base, knob, other, tag, tab")
    };
    meets(&collisions(&two(34.0)), &["#3 / #4"]);
    passes(&two(37.5));
}

// Value: protects=a round disc on a knob holds a lever on its pin at every angle, a tab that reaches over the lever as it is drawn
// does not; fails_when=what is glued to the knob counts as a stop at its drawn angle; why_new=only the part with the thread was cut
// down to what it has at every angle; seam=none; no_claim=that the lever does come off
#[test]
fn a_tab_on_a_knob_is_no_stop_for_a_lever() {
    let own = lever(20);
    let own = own
        .split("    let stop = ")
        .next()
        .expect("the lever and its shoe");
    let over = |shape: &str| {
        let parts = [
            plate(&["bar(8mm, 0mm, 0mm, -1mm, 14.4mm)"]),
            KNOB.to_string(),
            format!("    let tab = fuse({shape}, bar(8mm, 40mm, 0mm, 8mm, 16mm));\n"),
            glued("knob", "tab", [40.0, 0.0, 8.0]),
            own.to_string() + &glued("base", "shoe", [0.0; 3]),
        ];
        machine(&parts, "base, knob, tab, lever, shoe")
    };
    let loose = |shape| Machine::of(&over(shape)).loose();
    assert_eq!(loose("bar(90mm, 40mm, 0mm, 14.8mm, 17.8mm)"), []);
    let tab = loose("move(box(46mm, 8mm, 3mm), 0mm, -4mm, 14.8mm)");
    let is_told =
        |text: &str| text.contains("a printed screw turns part #2 `tab` against the others");
    assert!(
        matches!(&tab[..], [(Indeterminate, text)] if is_told(text)),
        "{tab:#?}"
    );
}

// Value: protects=machines that are right as drawn and as they turn: the grip that spins on the pin of a hand wheel, the pin glued in
// or one piece with the knob; a small printed screw in a knob; a ring on a nut that a stud goes through; a lever that turns on the
// screw itself; fails_when=a part that goes round with the knob is judged against all that the knob takes up, or a bore on the axis is
// filled; why_new=the parts beside a turned one stood for all others; seam=none; no_claim=the grip against the rest of the machine
#[test]
fn what_goes_round_with_a_knob_is_not_in_its_way() {
    let grip = |on: &str| {
        let own = format!("    let grip = cut(bar(14mm, 50mm, 0mm, 8.3mm, 19mm), bar(8.6mm, 50mm, 0mm, 7mm, 30mm));
    pivot(provide({on}.axle, Pin {{ d: 8mm }}, bar(8mm, 50mm, 0mm, 8.3mm, 19mm)), provide(grip.bore, Pin {{ d: 8.6mm }}, bar(8.6mm, 50mm, 0mm, 8.3mm, 19mm)), -20deg, 20deg, 0deg);
    let stop = cut(bar(13mm, 50mm, 0mm, 19.3mm, 26mm), bar(8mm, 50mm, 0mm, 7mm, 24mm));\n");
        own + &glued(on, "stop", [50.0, 0.0, 23.0])
    };
    let one = "    let knob = fuse(bar(30mm, 40mm, 0mm, 0mm, 8mm), thread, bar(8mm, 50mm, 0mm, 7mm, 24mm));\n    screw(hole, thread);\n";
    passes(&machine(
        &[plate(&[]), one.into(), grip("knob")],
        "base, knob, grip, stop",
    ));
    let two = "    let knob = cut(fuse(bar(30mm, 40mm, 0mm, 0mm, 8mm), thread), bar(8mm, 50mm, 0mm, 4mm, 9mm));
    screw(hole, thread);
    let pin = bar(8mm, 50mm, 0mm, 4mm, 24mm);\n";
    let glue = glued("knob", "pin", [50.0, 0.0, 4.0]);
    passes(&machine(
        &[plate(&[]), two.into(), glue, grip("pin")],
        "base, knob, pin, grip, stop",
    ));
    let small = "    let small = move(down(printed_thread_hole(6mm, 1.5mm, 6mm)), 49mm, 0mm, 8mm);
    let knob = cut(fuse(bar(30mm, 40mm, 0mm, 0mm, 8mm), thread), small);
    screw(hole, thread);
    let own = move(down(printed_thread(6mm, 1.5mm, 5mm)), 49mm, 0mm, 8mm);
    let grub = fuse(bar(9mm, 49mm, 0mm, 8mm, 11mm), own);
    screw(small, own);\n";
    passes(&machine(&[plate(&[]), small.into()], "base, knob, grub"));
    let ring = "    let stud = printed_thread(10mm, 2mm, 30mm);
    let base = fuse(move(box(80mm, 60mm, 12mm), -40mm, -30mm, -12mm), stud);
    let own = printed_thread_hole(10mm, 2mm, 12mm);
    let nut = cut(bar(24mm, 0mm, 0mm, 0mm, 12mm), own);
    screw(own, stud, turning(own));
    let ring = cut(bar(20mm, 0mm, 0mm, 12mm, 16mm), bar(12mm, 0mm, 0mm, 11mm, 17mm));\n";
    passes(&machine(
        &[ring.into(), glued("nut", "ring", [8.0, 0.0, 12.0])],
        "base, nut, ring",
    ));
    let pin = "    let pin = fuse(bar(12mm, 40mm, 0mm, 0mm, 8.4mm), bar(20mm, 40mm, 0mm, 8.4mm, 13mm), thread);
    screw(hole, thread);
    let lever = cut(move(box(50mm, 16mm, 8mm), 0mm, -8mm, 0.2mm), bar(12.6mm, 40mm, 0mm, -1mm, 20mm));
    pivot(provide(pin.pin, Pin { d: 12mm }, bar(12mm, 40mm, 0mm, 0.2mm, 8.2mm)), provide(lever.bore, Pin { d: 12.6mm }, bar(12.6mm, 40mm, 0mm, 0.2mm, 8.2mm)), -20deg, 20deg, 0deg);\n";
    passes(&machine(&[plate(&[]), pin.into()], "base, pin, lever"));
}

// Value: protects=a tag that a second bolt holds to the base cannot turn: it is where it is drawn, and the lever that misses it
// there passes; fails_when=all that is fixed to a part with a thread is taken round, whatever else holds it; why_new=a unit had no
// second place to be held at; seam=none; no_claim=what the knob itself takes up then (all of its turn, as before)
#[test]
fn what_the_machine_holds_at_a_second_place_does_not_turn() {
    let parts = [
        plate(&[POST]).replace("), hole)", "), fuse(hole, bar(2.5mm, 62mm, 0mm, -9mm, 1mm)))"),
        KNOB.to_string(),
        "    let tag = cut(fuse(move(box(20mm, 8mm, 3mm), 46mm, -4mm, 8mm), move(box(8mm, 8mm, 9mm), 58mm, -4mm, 0mm)), bar(3.4mm, 62mm, 0mm, -1mm, 12mm));\n".to_string(),
        glued("knob", "tag", [47.0, 0.0, 8.0]),
        bolted("base", "tag", &[[62.0, 0.0]], 0.0, 16),
        lever(34),
    ];
    let own = machine(&parts, &format!("base, knob, tag, {RIG}"));
    assert_eq!(Machine::of(&own).hits(), []);
    passes(&own);
    // (Without the bolt it goes round.)
    let loose = own.replace(&bolted("base", "tag", &[[62.0, 0.0]], 0.0, 16), "");
    meets(&Machine::of(&loose).hits(), &["`tag`", "`lever`"]);
}

// Value: protects=what is true at some angle of a screw is no proof that a machine cannot be put together: a small screw in the knob
// has a wing that reaches a tag beside it when it points there, and as it is drawn it does not; fails_when=all that the wing takes up
// in a turn counts as there in every finished machine; why_new=two parts of one unit stood to each other in one way only; seam=none;
// no_claim=that an order is found
#[test]
fn a_wing_that_may_point_at_a_tag_proves_nothing_about_the_order() {
    let parts = "    let small = move(down(printed_thread_hole(6mm, 1.5mm, 6mm)), 46mm, 0mm, 8mm);
    let knob = cut(fuse(bar(30mm, 40mm, 0mm, 0mm, 8mm), thread), small);
    screw(hole, thread);
    let own = move(down(printed_thread(6mm, 1.5mm, 5mm)), 46mm, 0mm, 8mm);
    let grub = fuse(bar(7mm, 46mm, 0mm, 8mm, 11mm), move(box(2mm, 9mm, 3mm), 45mm, 0mm, 8mm), own);
    screw(small, own);
    let tag = move(box(4mm, 8mm, 3mm), 35mm, -4mm, 8mm);\n";
    let glue = glued("knob", "tag", [36.0, 0.0, 8.0]);
    let machine = Machine::of(&machine(
        &[plate(&[]), parts.into(), glue],
        "base, knob, grub, tag",
    ));
    let told = machine.collisions();
    assert!(
        matches!(&told[..], [(Fail, text)] if text.starts_with("#2 / #3")),
        "{told:#?}"
    );
    // (The search by straight ways alone: the proofs are the same.)
    let view = check_view(&machine.design);
    let solved = solve(&view, &machine.graph);
    let (backend, search) = (&mut OcctBackend::new(), OrderSearch::Exhaustive);
    let order = solve_order_with_search(&view, &machine.graph, &solved, backend, &[], search);
    assert!(order.proof().is_none(), "{}", order.detail);
}
