//! What is bought and fixed to a part (`reference(…)`) in the insertion order, on the kernel: it goes
//! where that part goes and is in the way wherever that is.
//!
//! Every machine is asked three times: with the bought body as a part of its own glued on (`Own`),
//! as one piece with the part it sits on (`Fused`), and as `reference(…)` (`Bought`). How much room
//! there is over the body is known in numbers, so the fused machine's verdict is too; the bought one
//! goes together where one of the other two does.
mod common;

use common::orders::{says, Says};
use datum_core::assembly::{build_graph, solve};
use datum_core::insertion::{solve_order_with_search, InsertionOrder, OrderSearch};
use datum_occt::OcctBackend;

/// The insertion order of `src` and its mounting instructions, on the view the commands search.
fn mounted_by(src: &str, search: OrderSearch) -> (InsertionOrder, String) {
    datum_occt::measure_stacks();
    let compiled = datum_core::pipeline::compile(src);
    assert!(compiled.accepted(), "{:?}\n{src}", compiled.diagnostics);
    let d = datum_core::mechanism::check_view(&compiled.design.expect("design"));
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let order = solve_order_with_search(&d, &graph, &solved, &mut OcctBackend::new(), &[], search);
    let text = datum_core::mounting::instructions(&d, &graph, &solved, &order).render();
    (order, text)
}

fn ordered(src: &str) -> bool {
    let (order, _) = mounted_by(src, OrderSearch::Pruned);
    let decided = says(&order) != Says::NotMeasured;
    assert!(decided, "{}\n{src}", order.detail);
    order.is_ordered()
}

/// `src` with the word that the machine stands in its member `name`.
fn placed(src: &str, name: &str) -> String {
    let emit = src.rfind("    emit ").expect("an emit");
    format!("{}    place({name});\n{}", &src[..emit], &src[emit..])
}

/// How the message ends that says that `name` keeps the machine from going together.
fn named(order: &InsertionOrder, name: &str) -> bool {
    named_with(order, "there is an order only", name)
}

fn named_with(order: &InsertionOrder, there_is: &str, name: &str) -> bool {
    let without = format!("{there_is} without `{name}` (part #");
    let word = format!("if the machine stands in it, write `place({name});`");
    order.detail.contains(&without) && order.detail.ends_with(&word)
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum As {
    Own,
    Fused,
    Bought(&'static str),
}

/// A machine: its parts, the one the body is fixed to, the body, the glue lines between the parts and
/// that of the body (a marker each), and whether the ground part is bought as well.
struct Machine {
    bought_ground: bool,
    parts: Vec<(&'static str, String)>,
    on: &'static str,
    body: String,
    glued: Vec<([&'static str; 2], String)>,
    foot: String,
}

fn cuboid([w, d, h]: [f64; 3], [x, y, z]: [f64; 3]) -> String {
    format!("move(box({w:.4}mm, {d:.4}mm, {h:.4}mm), {x:.4}mm, {y:.4}mm, {z:.4}mm)")
}

/// A marker whose axis is along `z`, or along `x`.
fn mark(along: &str, [x, y, z]: [f64; 3]) -> String {
    let marker = match along {
        "x" => "rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg)",
        _ => "cylinder(1mm, 1mm, datum_z())",
    };
    format!("move({marker}, {x:.4}mm, {y:.4}mm, {z:.4}mm)")
}

impl Machine {
    fn ground(&self, turned: bool) -> &'static str {
        let at = if turned { self.parts.len() - 1 } else { 0 };
        self.parts[at].0
    }

    /// `turned`: the members the other way round, so another one is the ground. `hinged`: a lever
    /// beside it, built in its seat, makes it a mechanism, which is searched round corners as well.
    fn source(&self, how: As, turned: bool, hinged: bool) -> String {
        let mut lines = Vec::new();
        for (name, solid) in &self.parts {
            let whole = match how == As::Fused && *name == self.on {
                true => format!("fuse({solid}, {})", self.body),
                false => solid.clone(),
            };
            let whole = match self.bought_ground && *name == self.ground(turned) {
                true => format!("reference({whole})"),
                false => whole,
            };
            lines.push(format!("let {name} = {whole};"));
        }
        let mut members: Vec<&str> = self.parts.iter().map(|p| p.0).collect();
        if turned {
            members.reverse();
        }
        let mut joins: Vec<(&str, [&str; 2], &str)> = Vec::new();
        for (pair, at) in &self.glued {
            joins.push(("glue", *pair, at));
        }
        match how {
            As::Fused => {}
            As::Own => {
                lines.push(format!("let servo = {};", self.body));
                joins.push(("glue", [self.on, "servo"], &self.foot));
            }
            As::Bought(by) => {
                lines.push(format!("let servo = reference({});", self.body));
                joins.push((by, [self.on, "servo"], &self.foot));
            }
        }
        if how != As::Fused {
            members.push("servo");
        }
        for (i, (kind, [a, b], at)) in joins.into_iter().enumerate() {
            lines.push(format!("let k{i} = {at};"));
            lines.push(format!(
                "{kind}(provide({a}.k{i}, Seat {{ d: 1mm }}, k{i}), provide({b}.k{i}, Seat {{ d: 1mm }}, k{i}));"
            ));
        }
        if hinged {
            lines.push(
                "let axle = move(cylinder(4mm, 6mm, datum_z()), 305mm, 3mm, 0mm);
    let bore = move(cylinder(4.4mm, 5mm, datum_z()), 305mm, 3mm, 0mm);
    let lever = cut(move(box(10mm, 6mm, 3mm), 300mm, 0mm, 1mm), bore);
    pivot(provide(axle.pin, Seat { d: 4mm }, axle), provide(lever.bore, Seat { d: 4.4mm }, bore));"
                    .to_string(),
            );
            members.extend(["axle", "lever"]);
        }
        format!(
            "struct Seat {{ d: Length }}\nfn main() {{\n    process fdm;\n    {}\n    emit assembly({});\n}}\n",
            lines.join("\n    "),
            members.join(", ")
        )
    }
}

/// Deterministic numbers for the machines below.
struct Draw(u64);

impl Draw {
    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        lo + (hi - lo) * ((self.0 >> 33) as f64 / (1u64 << 31) as f64)
    }

    fn one_of<T: Copy>(&mut self, all: &[T]) -> T {
        all[(self.between(0.0, all.len() as f64) as usize).min(all.len() - 1)]
    }
}

/// A sled behind a mouth `room` over it and the body, in a chamber that is closed all round.
fn tunnel(draw: &mut Draw, room: f64) -> Machine {
    let (high, body) = (draw.between(4.0, 8.0), draw.between(6.0, 16.0));
    let (long, wide) = (draw.between(6.0, 16.0), draw.between(6.0, 16.0));
    let mouth = high + body + room;
    let inside = mouth.max(high + body) + draw.between(1.0, 6.0);
    let (x, y) = (
        54.5 + draw.between(0.0, 20.0 - long),
        10.0 + draw.between(0.0, 20.0 - wide),
    );
    Machine {
        bought_ground: false,
        parts: vec![
            (
                "housing",
                format!(
                    "cut({}, fuse({}, {}))",
                    cuboid([80.0, 40.0, inside + 11.0], [0.0; 3]),
                    cuboid([41.0, 30.0, mouth], [-1.0, 5.0, 5.0]),
                    cuboid([35.0, 30.0, inside], [40.0, 5.0, 5.0])
                ),
            ),
            ("sled", cuboid([20.0, 20.0, high], [54.5, 10.0, 5.0])),
        ],
        on: "sled",
        body: cuboid([long, wide, body], [x, y, 5.0 + high]),
        glued: vec![(
            ["housing", "sled"],
            mark("x", [74.5, 20.0, 5.0 + high / 2.0]),
        )],
        foot: mark("z", [x + long / 2.0, y + wide / 2.0, 5.0 + high]),
    }
}

/// A lid with the body under it, through a collar that is `room` wider than the body.
fn lid(draw: &mut Draw, room: f64) -> Machine {
    let (side, deep) = (draw.between(8.0, 20.0), draw.between(5.0, 12.0));
    let mouth = side + room;
    Machine {
        bought_ground: false,
        parts: vec![
            (
                "pot",
                format!(
                    "cut({}, fuse({}, {}))",
                    cuboid([40.0; 3], [0.0; 3]),
                    cuboid([34.0, 34.0, 30.0], [3.0; 3]),
                    cuboid(
                        [mouth, mouth, 10.0],
                        [20.0 - mouth / 2.0, 20.0 - mouth / 2.0, 32.0]
                    )
                ),
            ),
            (
                "lid",
                format!(
                    "fuse({}, {})",
                    cuboid([40.0, 40.0, 4.0], [0.0, 0.0, 40.05]),
                    cuboid([3.0, 3.0, 8.0], [18.5, 18.5, 32.05])
                ),
            ),
        ],
        on: "lid",
        body: cuboid(
            [side, side, deep],
            [20.0 - side / 2.0, 20.0 - side / 2.0, 32.05 - deep],
        ),
        glued: vec![(["pot", "lid"], mark("z", [2.0, 2.0, 40.025]))],
        foot: mark("z", [20.0, 20.0, 32.05]),
    }
}

/// A portal pushed along slots in the base over the body, which sits in a pocket of the base under a
/// bar: `room` over it. The portal comes last.
fn portal(draw: &mut Draw, room: f64) -> Machine {
    let (high, long, wide) = (
        draw.between(6.0, 16.0),
        draw.between(6.0, 16.0),
        draw.between(6.0, 20.0),
    );
    let (x, y, top) = (draw.between(20.0, 40.0), 15.0, 12.0 + high + room);
    let slot = |y: f64| {
        format!(
            "{}, {}",
            cuboid([81.0, 4.0, 4.0], [-1.0, y, 4.0]),
            cuboid([81.0, 2.0, 9.0], [-1.0, y + 1.0, 5.0])
        )
    };
    let foot = |y: f64| {
        format!(
            "{}, {}",
            cuboid([8.0, 3.4, 3.4], [70.9, y + 0.3, 4.3]),
            cuboid([8.0, 1.6, top - 0.3], [70.9, y + 1.2, 4.3])
        )
    };
    let pocket = cuboid([long + 0.4, wide + 0.4, 4.0], [x - 0.2, y - 0.2, 9.0]);
    Machine {
        bought_ground: false,
        parts: vec![
            (
                "base",
                format!(
                    "fuse(cut({}, fuse({}, {}, {pocket})), {})",
                    cuboid([100.0, 50.0, 12.0], [0.0; 3]),
                    slot(4.0),
                    slot(42.0),
                    cuboid([5.0, 40.0, top + 4.0], [79.0, 5.0, 0.0])
                ),
            ),
            (
                "portal",
                format!(
                    "fuse({}, {}, {})",
                    foot(4.0),
                    foot(42.0),
                    cuboid([8.0, 40.0, 4.0], [70.9, 5.0, top])
                ),
            ),
        ],
        on: "base",
        body: cuboid([long, wide, high + 3.0], [x, y, 9.0]),
        glued: vec![(["base", "portal"], mark("x", [78.95, 24.0, top + 2.0]))],
        foot: mark("z", [x + long / 2.0, y + wide / 2.0, 9.0]),
    }
}

// Value: protects=a bought body fixed to a part goes along with it and is in the way wherever that is:
// a sled under a portal, a lid through a collar, a portal over the part that carries it, whichever of
// them is the ground, own or bought, glued, attached or nested, in a mechanism or not; fails_when=one of the ways a part takes
// looks at own parts alone (ORDERED through a servo that does not pass, #67), or the body is judged
// against the part it sits on (NO-ORDER where it passes); why_new=reference geometry was looked at on
// runs along a path only; seam=none; no_claim=what the body touches on its own part
#[test]
fn a_bought_body_passes_where_a_fused_one_or_a_part_of_its_own_does() {
    let mut draw = Draw(67);
    type Made = fn(&mut Draw, f64) -> Machine;
    let kinds: [(&str, Made); 3] = [("tunnel", tunnel), ("lid", lid), ("portal", portal)];
    let mut cases = Vec::new();
    for round in 0..4 {
        for (kind, machine) in kinds {
            let room = if round % 2 == 0 { -1.0 } else { 1.0 } * draw.one_of(&[0.5, 1.0, 2.5]);
            let (turned, hinged) = (draw.one_of(&[true, false]), draw.one_of(&[true, false]));
            let mut made = machine(&mut draw, room);
            made.bought_ground = draw.one_of(&[true, false]);
            // (What is attached to the ground part is the place the machine stands in.)
            let by = match made.ground(turned) == made.on {
                true => draw.one_of(&["glue", "nest"]),
                false => draw.one_of(&["glue", "attach", "nest"]),
            };
            let what = format!(
                "{kind} {room} {by} {turned} {hinged} {}",
                made.bought_ground
            );
            let ask = move |how| made.source(how, turned, hinged);
            cases.push((what, room, by, ask));
        }
    }
    std::thread::scope(|s| {
        for (what, room, by, ask) in &cases {
            s.spawn(move || {
                let fused = ordered(&ask(As::Fused));
                assert_eq!(fused, *room > 0.0, "{what}");
                let want = fused || ordered(&ask(As::Own));
                assert_eq!(
                    ordered(&ask(As::Bought(by))),
                    want,
                    "{what}\n{}",
                    ask(As::Bought(by))
                );
            });
        }
    });
}

// Value: protects=a bought part that only rests on another counts as well, unless the design names it with
// `place(…)`: on the ground part it keeps a tunnel off, and the message names it with the word; on a sled that
// goes in it is put on in a step of its own; fails_when=what rests somewhere is left out without a word
// (ORDERED through it); why_new=it was, as a workpiece; seam=none
#[test]
fn a_bought_part_that_only_rests_counts() {
    let low = tunnel(&mut Draw(1), -2.0).source(As::Bought("rest"), true, false);
    let (order, _) = mounted_by(&low, OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    assert!(named(&order, "servo"), "{}", order.detail);
    assert!(ordered(&placed(&low, "servo")));
    let high = tunnel(&mut Draw(1), 2.0).source(As::Bought("rest"), false, false);
    let (order, text) = mounted_by(&high, OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}", order.detail);
    assert!(text.contains("Set `servo` down on `sled`"), "{text}");
}

// Value: protects=where nothing is located and the parts are lowered one by one, a bought part goes in like the
// others, bolted to what is below it or not, and the place a machine stands in does not; fails_when=the word
// is read by the search along the mates alone; why_new=that search never told bought parts from own ones; seam=none
#[test]
fn a_place_is_left_out_where_parts_are_only_lowered() {
    let stacked = stacked(
        "    let hood = reference(move(box(60mm, 60mm, 5mm), -30mm, -30mm, 30mm));
    emit assembly(base, lid, hood);
",
    );
    let (order, _) = mounted_by(&stacked, OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}", order.detail);
    assert_eq!(order.order, [0, 1, 2]);
    for search in [OrderSearch::Pruned, OrderSearch::Exhaustive] {
        let (order, _) = mounted_by(&placed(&stacked, "hood"), search);
        assert!(order.is_ordered(), "{}", order.detail);
        assert_eq!((&order.order[..], order.hardware.len()), (&[0, 1][..], 1));
    }
}

/// Two plates, the upper one bolted down on the lower one, and `more`.
fn stacked(more: &str) -> String {
    format!(
        "struct Bore {{ d: Length, fit: FitClass }}
fn plate(z: Length) -> Solid {{
    let body = move(bore_hole(cylinder(40mm, 6mm, datum_z()), 9mm, datum_z()), 0mm, 0mm, z);
    provide(body.inner, Bore {{ d: 9mm, fit: H12 }});
    return body;
}}
fn main() {{
    process fdm;
    let base = plate(0mm);
    let lid = plate(6mm);
    bolt(lid.inner, base.inner, cap_screw(M8, 25));
{more}}}
"
    )
}

// Value: protects=a bolt into the place the machine stands in has a step, and is judged past all of the place,
// also what is over its head; fails_when=the search ends with the bolt still in (ORDERED without a step for it),
// or says of a bolt that a beam of the field covers that it goes in before the machine stands there; why_new=no
// place was bolted to anything; seam=none; no_claim=the ways of the parts that go on after such a bolt
#[test]
fn a_bolt_into_the_place_goes_in_past_all_of_it() {
    let lowered = |more: &str| {
        let all = stacked(&format!(
            "{more}    place(lid);\n    emit assembly(base, lid, hood);\n"
        ));
        all.replace("= plate(6mm)", "= reference(plate(6mm))")
    };
    let hood =
        |z: &str| format!("    let hood = BODY(move(box(60mm, 60mm, 5mm), -30mm, -30mm, {z}));\n");
    // (A beam of the field over the head of the bolt that holds the base in it.)
    let mated = |more: &str| {
        written(
            &format!(
                "    let at = move(cylinder(3mm, 1mm, z), 10mm, 10mm, 0mm);
    let base = cut(box(60mm, 40mm, 5mm), move(cylinder(3.4mm, 7mm, z), 10mm, 10mm, -1mm));
    let lid = move(box(20mm, 20mm, 5mm), 35mm, 10mm, 5mm);
    let on = move(m, 45mm, 20mm, 5mm);
    glue(provide(base.lid, Seat {{ d: 1mm }}, on), provide(lid.base, Seat {{ d: 1mm }}, on));
    let tap = move(cylinder(2.5mm, 9mm, z), 10mm, 10mm, -8.5mm);
    let field = BODY(cut(move(box(100mm, 80mm, 10mm), -20mm, -20mm, -10mm), tap));
    bolt(provide(field.foot, Seat {{ d: 3mm }}, at), provide(base.foot, Seat {{ d: 3mm }}, at), cap_screw(M3, 10));
    let beam = BODY(move(box(30mm, 100mm, 5mm), -5mm, -30mm, 12mm));
    place(field);
{more}    emit assembly(base, lid, field, beam);
"
            ),
            true,
        )
    };
    let high = lowered(&hood("80mm").replace("BODY", "reference"));
    let low = lowered(&hood("24mm").replace("BODY", "reference"));
    for search in [OrderSearch::Pruned, OrderSearch::Exhaustive] {
        for (free, blocked, hood, after) in [
            (&high, &placed(&low, "hood"), "hood", [0, 2].as_slice()),
            (&mated(""), &mated("    place(beam);\n"), "beam", &[0, 1, 3]),
        ] {
            let (order, text) = mounted_by(free, search);
            assert!(order.is_ordered(), "{}", order.detail);
            assert_eq!((&order.order[..], order.hardware.len()), (after, 1));
            assert!(text.contains("and tighten: it holds `base` to `"), "{text}");
            let (order, _) = mounted_by(blocked, search);
            assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
            let why = format!("`{hood}` (part #");
            assert!(order.detail.contains(&why), "{}", order.detail);
        }
    }
}

// Value: protects=where parts are only lowered the message names the bought part that keeps them out, one that is
// shut in, one that went in before, and the first part; fails_when=that search says the numbers of the parts
// alone; why_new=only the search along the mates asked what the machine may stand in; seam=none
#[test]
fn what_keeps_lowered_parts_out_is_named() {
    let shut_in = "fn main() {
    process fdm;
    let frame = cut(box(60mm, 60mm, 40mm), move(box(40mm, 70mm, 30mm), 10mm, -5mm, 5mm));
    let block = reference(move(box(20mm, 20mm, 20mm), 20mm, 20mm, 5mm));
    emit assembly(frame, block);
}
";
    let hooded = stacked(
        "    let hood = reference(move(box(60mm, 60mm, 5mm), -30mm, -30mm, 30mm));
    emit assembly(base, hood, lid);
",
    );
    for (source, name) in [(shut_in, "block"), (hooded.as_str(), "hood")] {
        let (order, _) = mounted_by(source, OrderSearch::Pruned);
        assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
        let it_is = named_with(&order, "there is an order", name);
        assert!(it_is, "{}", order.detail);
        assert!(ordered(&placed(source, name)));
    }
    let below = "fn main() {
    process fdm;
    let hood = reference(move(box(60mm, 60mm, 5mm), -30mm, -30mm, 8mm));
    let base = cylinder(40mm, 6mm, datum_z());
    emit assembly(hood, base);
}
";
    let (order, _) = mounted_by(below, OrderSearch::Pruned);
    let word = "`hood`, the first part, is bought and in the way: if the machine stands in it, name a part of \
                the machine first in `assembly(…)`, and write `place(hood);`";
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    assert!(order.detail.ends_with(word), "{}", order.detail);
}

// Value: protects=a machine with a living hinge is put together past the place it is attached to, and one that
// is not named is named in the message; fails_when=the planner of such a machine refuses every `attach`, and
// takes the place for an obstacle (INDETERMINATE); why_new=no hinge had a bought part beside it; seam=none
#[test]
fn a_living_hinge_is_mounted_beside_the_place() {
    let clip = include_str!("../../../examples/printed_living_hinge.datum");
    let end = "    return assembly(base, lid);";
    assert!(clip.contains(end), "the example changed");
    let beside = |place: &str| {
        let more = format!(
            "    let fixture = reference(move(box(10mm, 7mm, 8mm), -34mm, -3.5mm, 0mm));
    let side = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, -90deg), -24mm, 0mm, 4mm);
    attach(provide(base.side, WebEnd {{ w: 8mm }}, side), provide(fixture.side, WebEnd {{ w: 8mm }}, side));
{place}    return assembly(base, lid, fixture);"
        );
        clip.replace(end, &more)
    };
    let (order, _) = mounted_by(&beside("    place(fixture);\n"), OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}", order.detail);
    assert_eq!(order.order, [0, 1]);
    let (order, _) = mounted_by(&beside(""), OrderSearch::Pruned);
    assert!(order.is_indeterminate(), "{}", order.detail);
    assert!(named(&order, "fixture"), "{}", order.detail);
}

/// A sled in a tunnel along X, whose mouth is 12 mm high and the chamber behind it 30 mm. `more`: what is
/// on the sled.
fn sled_in_a_tunnel(more: &str) -> String {
    format!(
        "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let side = rotate(m, 0, 1, 0, 90deg);
    let mouth = move(box(41mm, 30mm, 12mm), -1mm, 5mm, 5mm);
    let tunnel = cut(box(80mm, 40mm, 45mm), fuse(mouth, move(box(35mm, 30mm, 30mm), 40mm, 5mm, 5mm)));
    let sled = move(box(20mm, 20mm, 6mm), 55mm, 10mm, 5mm);
    let servo = reference(move(box(10mm, 10mm, 12mm), 60mm, 15mm, 11mm));
    let back = move(side, 75mm, 20mm, 8mm);
    glue(provide(tunnel.back, Seat {{ d: 1mm }}, back), provide(sled.back, Seat {{ d: 1mm }}, back));
    let top = move(m, 65mm, 20mm, 11mm);
{more}}}
"
    )
}

// Value: protects=the machines of #189: a servo attached to the ground part keeps the tunnel off it, and a bought
// panel that the ground part's neck goes through keeps the hood off, unless the design names them as the place;
// fails_when=what the ground part is attached to, or goes through, is left out without a word (ORDERED); why_new=it
// was documented so; seam=none
#[test]
fn what_the_ground_part_is_attached_to_or_goes_through_counts() {
    let servo = sled_in_a_tunnel(
        "    attach(provide(sled.top, Seat { d: 1mm }, top), provide(servo.foot, Seat { d: 1mm }, top));
    emit assembly(sled, tunnel, servo);
",
    );
    let panel = "struct Seat { d: Length }
struct Panel { d: Length, t: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let neck = move(cylinder(8mm, 12mm, z), 50mm, 30mm, 11mm);
    let base = fuse(box(100mm, 60mm, 5mm), move(cylinder(20mm, 6mm, z), 50mm, 30mm, 5mm), neck);
    let bore = move(cylinder(8.4mm, 6mm, z), 50mm, 30mm, 10mm);
    let panel = reference(cut(move(box(30mm, 30mm, 4mm), 35mm, 15mm, 11mm), bore));
    let room = fuse(move(box(40mm, 40mm, 25mm), 30mm, 10mm, 9.5mm), move(cylinder(22mm, 10mm, z), 50mm, 30mm, 3mm));
    let hood = fuse(cut(move(box(60mm, 50mm, 40mm), 20mm, 5mm, 7mm), room), move(box(5mm, 5mm, 2mm), 22mm, 7mm, 5mm));
    let at = move(cylinder(8mm, 1mm, z), 50mm, 30mm, 11mm);
    panel_mount(provide(panel.h, Panel { d: 8mm, t: 4mm }, at), provide(base.h, Panel { d: 8mm, t: 4mm }, at));
    let b = move(m, 24mm, 9mm, 5mm);
    glue(provide(base.b, Seat { d: 1mm }, b), provide(hood.b, Seat { d: 1mm }, b));
    emit assembly(base, panel, hood);
}
";
    for (source, name) in [(servo.as_str(), "servo"), (panel, "panel")] {
        let (order, _) = mounted_by(source, OrderSearch::Pruned);
        assert_eq!(says(&order), Says::NotFound, "{name}: {}", order.detail);
        assert!(named(&order, name), "{}", order.detail);
        let (order, _) = mounted_by(&placed(source, name), OrderSearch::Pruned);
        assert!(order.is_ordered(), "{name}: {}", order.detail);
        let outside = format!("put together outside `{name}`, where it stands in the end");
        assert!(order.detail.contains(&outside), "{}", order.detail);
    }
}

// Value: protects=the machine of #190: with a spring in it, a bought part that is fixed between two parts counts
// as it does without; fails_when=the search with springs leaves it out (ORDERED through the servo); why_new=it
// did, as such a search did not end in time; seam=none
#[test]
fn a_bought_part_between_two_parts_counts_beside_a_spring() {
    let between = sled_in_a_tunnel(
        "    glue(provide(sled.top, Seat { d: 1mm }, top), provide(servo.foot, Seat { d: 1mm }, top));
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, z), 12mm, 12mm, 4mm);
    let stand = move(fuse(box(48mm, 24mm, 4mm), post, pin), 200mm, 0mm, 0mm);
    let spin = move(cylinder(13mm, 34mm, z), 212mm, 12mm, 4mm);
    let hole = move(cylinder(13.6mm, 5mm, z), 212mm, 12mm, 36mm);
    let cap = cut(move(box(48mm, 24mm, 4mm), 200mm, 0mm, 36mm), hole);
    let deck = move(m, 244mm, 12mm, 36mm);
    glue(provide(stand.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, deck));
    let low = provide(stand.spring_seat, Seat { d: 18mm }, spin);
    let high = provide(cap.spring_seat, Seat { d: 18mm }, hole);
    let rod = provide(stand.spring_guide, Seat { d: 13mm }, spin);
    spring(low, high, compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(rod, 0.7mm));
    let far = move(m, 2mm, 2mm, 0mm);
    glue(provide(tunnel.far, Seat { d: 1mm }, far), provide(stand.far, Seat { d: 1mm }, far));
    let roof = move(m, 65mm, 20mm, 23mm);
    glue(provide(tunnel.servo, Seat { d: 1mm }, roof), provide(servo.top, Seat { d: 1mm }, roof));
    emit assembly(tunnel, sled, servo, stand, cap);
",
    );
    let mouth =
        |high: &str| between.replace("box(41mm, 30mm, 12mm)", &format!("box(41mm, 30mm, {high})"));
    // (The servo is 10 mm wide and 12 mm high.)
    let low = mouth("9mm");
    let (order, _) = mounted_by(&low, OrderSearch::Pruned);
    assert!(!order.is_ordered(), "{}", order.detail);
    assert!(named(&order, "servo"), "{}", order.detail);
    // (#201: a design without bolts named its spring twice.)
    let springs = order.detail.matches("spring #0 at").count();
    assert_eq!(springs, 1, "{}", order.detail);
    // (A mouth as high as the servo lets that in first, which goes up into its place then, and one as high
    // as the chamber the sled with it.)
    for source in [placed(&low, "servo"), mouth("12mm"), mouth("30mm")] {
        let (order, _) = mounted_by(&source, OrderSearch::Pruned);
        assert!(order.is_ordered(), "{}", order.detail);
    }
}

// Value: protects=a bought body that sits over a boss of its part goes along with it like one in a pocket of
// it, and one the ground part sits in is named with the word for the place; fails_when=the body with the pocket
// is taken to be on nothing (ORDERED through a collar that is too narrow, #67); why_new=only the second operand
// of a `nest` counted; seam=none
#[test]
fn a_bought_body_is_on_its_part_whichever_of_the_two_has_the_pocket() {
    let over = |machine: &Machine, turned: bool| {
        let nested = machine.source(As::Bought("nest"), turned, false);
        let [lid, servo] =
            ["lid", "servo"].map(|n| format!("provide({n}.k1, Seat {{ d: 1mm }}, k1)"));
        let from = format!("nest({lid}, {servo})");
        assert!(nested.contains(&from), "{nested}");
        nested.replace(&from, &format!("nest({servo}, {lid})"))
    };
    let mut draw = Draw(3);
    for room in [-1.5, 1.5] {
        let found = ordered(&over(&lid(&mut draw, room), false));
        assert_eq!(found, room > 0.0, "{room}");
    }
    let wide = over(&lid(&mut draw, -1.5), true);
    let (order, _) = mounted_by(&wide, OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    assert!(named(&order, "servo"), "{}", order.detail);
}

// Value: protects=a bought motor held on the ground part by its own tapped holes is no field: where a part
// does not pass it there is no order, and the message names it; where one does the machine is ordered; the
// table a machine is screwed onto goes on last; fails_when=what the ground part is screwed to is left out
// without a word (ORDERED through the motor), or is on the machine from the start (NO-ORDER for a cover under
// it); why_new=the first operand of a bolt has the thread, so a motor cannot be fixed any other way; seam=none
#[test]
fn what_the_ground_part_is_screwed_to_is_not_left_out_without_a_word() {
    // The motor stands on a bracket, screwed on from below. A hood goes over it, whose opening is
    // smaller than the motor or not.
    let hooded = |opening: &str| {
        let main = "    let bores = fuse(move(cylinder(3.4mm, 7mm, z), 40mm, 30mm, -1mm), move(cylinder(3.4mm, 7mm, z), 60mm, 30mm, -1mm));
    let bracket = cut(box(100mm, 60mm, 5mm), bores);
    let taps = fuse(move(cylinder(2.5mm, 7mm, z), 40mm, 30mm, 4mm), move(cylinder(2.5mm, 7mm, z), 60mm, 30mm, 4mm));
    let motor = BODY(cut(fuse(move(cylinder(12mm, 6mm, z), 50mm, 30mm, 11mm), move(box(30mm, 30mm, 20mm), 35mm, 15mm, 17mm),
                              move(box(28mm, 12mm, 6mm), 36mm, 24mm, 5mm)), taps));
    let room = fuse(move(box(40mm, 40mm, 30mm), 30mm, 10mm, 16.5mm), move(cylinder(OPENING, 10mm, z), 50mm, 30mm, 10mm));
    let hood = fuse(cut(move(box(60mm, 50mm, 45mm), 20mm, 5mm, 11.5mm), room), move(box(5mm, 5mm, 6.5mm), 22mm, 7mm, 5mm));
    let leg = move(m, 24mm, 9mm, 5mm);
    glue(provide(bracket.leg, Seat { d: 1mm }, leg), provide(hood.leg, Seat { d: 1mm }, leg));
    let down = rotate(cylinder(3mm, 1mm, z), 1, 0, 0, 180deg);
    let a = move(down, 40mm, 30mm, 5mm);
    let b = move(down, 60mm, 30mm, 5mm);
    bolt(provide(motor.a, Seat { d: 3mm }, a), provide(bracket.a, Seat { d: 3mm }, a), cap_screw(M3, 8));
    bolt(provide(motor.b, Seat { d: 3mm }, b), provide(bracket.b, Seat { d: 3mm }, b), cap_screw(M3, 8));
    emit assembly(bracket, motor, hood);
";
        mounted_by(
            &written(&main.replace("OPENING", opening), true),
            OrderSearch::Pruned,
        )
    };
    let (order, _) = hooded("14mm");
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    assert!(named(&order, "motor"), "{}", order.detail);
    let (order, text) = hooded("44mm");
    assert!(order.is_ordered(), "{}", order.detail);
    let said = "1. Place `bracket` (the base). Every way in was checked with `motor` in place";
    assert!(text.starts_with(said), "{text}");
    // The machine stands on a table, screwed to it from above, with a cover inside its rim below.
    let stands = "    let rim = cut(box(60mm, 40mm, 10mm), move(box(40mm, 30mm, 6mm), 15mm, 5mm, -1mm));
    let base = move(cut(rim, move(cylinder(3.4mm, 12mm, z), 7mm, 20mm, -1mm)), 0mm, 0mm, 6mm);
    let cover = move(box(38mm, 28mm, 4mm), 16mm, 6mm, 7mm);
    let under = move(m, 35mm, 20mm, 11mm);
    glue(provide(base.under, Seat { d: 1mm }, under), provide(cover.top, Seat { d: 1mm }, under));
    let table = BODY(cut(move(box(100mm, 80mm, 6mm), -20mm, -20mm, 0mm), move(cylinder(2.5mm, 6mm, z), 7mm, 20mm, 1mm)));
    let foot = move(cylinder(3mm, 1mm, z), 7mm, 20mm, 6mm);
    bolt(provide(table.foot, Seat { d: 3mm }, foot), provide(base.foot, Seat { d: 3mm }, foot), cap_screw(M3, 12));
    emit assembly(base, cover, table);
";
    let (order, text) = mounted_by(&written(stands, true), OrderSearch::Pruned);
    assert_eq!(order.order, [0, 1, 2], "{}", order.detail);
    assert!(text.contains("3. Place `table` on `base`"), "{text}");
}

// Value: protects=two parts that are fixed to a bought block on the ground part, and to nothing else, are no
// unit that could go in as one: the block stays; fails_when=the bought block unites them (ORDERED, with a
// path for the pair that nothing holds together); why_new=a bought body was in no state of the search;
// seam=none; no_claim=a pair that is fastened together (cli_rigid_paths)
#[test]
fn a_bought_block_on_the_ground_makes_no_unit_of_two_parts() {
    let cartridge = include_str!("../../datum-cli/tests/fixtures/rigid_paths/cartridge.datum");
    let begin = cartridge.find("    let hole").expect("the frame ends");
    let main = cartridge.find("fn main() {").expect("the design");
    let parts = "    let hole = move(cylinder(1.25mm, 8mm, datum_z()), 0mm, 0mm, 0mm);
    let capsule = cut(move(box(5mm, 2mm, 3.1mm), -2.5mm, -1mm, 1.2mm), hole);
    let pin = move(cylinder(1.1mm, 3.1mm, datum_z()), 0mm, 0mm, 1.2mm);
    let marker = cylinder(1mm, 1mm, datum_z());
    let block = BODY(move(box(1mm, 1mm, 0.15mm), -0.5mm, -0.5mm, 1.02mm));
    let low = move(marker, 0mm, 0mm, 1.02mm);
    let high = move(marker, 0mm, 0mm, 1.2mm);
    glue(provide(frame.seat, Seat { d: 1mm }, low), provide(block.seat, Seat { d: 1mm }, low));
    glue(provide(block.a, Seat { d: 1mm }, high), provide(capsule.a, Seat { d: 1mm }, high));
    glue(provide(block.b, Seat { d: 1mm }, high), provide(pin.b, Seat { d: 1mm }, high));
    emit assembly(frame, capsule, pin, block);
";
    let frame = cartridge[main..begin].replacen("fn main() {\n    process fdm;\n", "", 1);
    let (order, _) = mounted_by(&written(&(frame + parts), true), OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
}

// Value: protects=a part that hangs on a bought one goes on after the part that carries that, and the step
// of the carrier says that the bought one was on it when its way in was checked; fails_when=the carrier
// counts as a part nothing hangs on (the horn is mounted in mid-air), or nothing says that the servo comes
// first; why_new=nobody is told to mount a bought part; seam=none
#[test]
fn a_part_on_a_bought_one_goes_on_after_what_carries_both() {
    let main = "    let base = box(80mm, 40mm, 5mm);
    let plate = move(box(30mm, 30mm, 5mm), 5mm, 5mm, 5mm);
    let servo = BODY(move(box(10mm, 10mm, 20mm), 15mm, 15mm, 10mm));
    let horn = move(box(30mm, 6mm, 3mm), 5mm, 17mm, 30mm);
    let a = move(m, 20mm, 20mm, 5mm);
    glue(provide(base.a, Seat { d: 1mm }, a), provide(plate.a, Seat { d: 1mm }, a));
    let b = move(m, 20mm, 20mm, 10mm);
    glue(provide(plate.b, Seat { d: 1mm }, b), provide(servo.b, Seat { d: 1mm }, b));
    let c = move(m, 20mm, 20mm, 30mm);
    glue(provide(servo.c, Seat { d: 1mm }, c), provide(horn.c, Seat { d: 1mm }, c));
    emit assembly(base, plate, horn, servo);
";
    let (order, text) = agreed(main);
    assert_eq!(order.order, [0, 1, 2], "{}", order.detail);
    let said = "moving down (−Z). `plate` is also joined to `servo` (adhesive bond). The way in was checked \
                with `servo` in place: put it there first";
    let step = text.lines().find(|l| l.contains("Bond `plate`"));
    assert!(step.is_some_and(|l| l.contains(said)), "{text}");
}

/// A machine in words of its own, with `BODY` for how the bought body is written: `reference(` or not.
fn written(main: &str, bought: bool) -> String {
    let main = main.replace("BODY", if bought { "reference" } else { "" });
    format!("struct Seat {{ d: Length }}\nfn main() {{\n    process fdm;\n    let z = datum_z();\n    let m = cylinder(1mm, 1mm, z);\n{main}}}\n")
}

/// Both searches on `main`, as a bought body and as a part of its own: ordered or not, all alike.
fn agreed(main: &str) -> (InsertionOrder, String) {
    let own = ordered(&written(main, false));
    let bought = written(main, true);
    let (order, text) = agreed_with_itself(&bought);
    assert!(!order.is_indeterminate(), "{}", order.detail);
    assert_eq!(order.is_ordered(), own, "{}\n{bought}", order.detail);
    (order, text)
}

/// Both searches on `src`, alike.
fn agreed_with_itself(src: &str) -> (InsertionOrder, String) {
    let (order, text) = mounted_by(src, OrderSearch::Pruned);
    let (reference, _) = mounted_by(src, OrderSearch::Exhaustive);
    assert_eq!(
        order, reference,
        "the pruned search diverged from the reference"
    );
    (order, text)
}

// Value: protects=a bought body that keeps another part out, but could go on after it, does: the
// machine is ordered and the instructions have a step for the body, after that part; fails_when=it is
// on its part from the start whatever happens (NO-ORDER, although the same body as a part of its own
// is ordered), or its step is not told; why_new=a bought body had no step; seam=none
#[test]
fn a_bought_body_that_can_go_on_later_does() {
    // A cover pushed in along the base, too low for the body, which stands free behind it.
    let (order, text) = agreed(
        "    let rail = move(box(60mm, 4mm, 20mm), 0mm, 0mm, 4mm);
    let base = fuse(box(60mm, 40mm, 4mm), rail, move(rail, 0mm, 36mm, 0mm), move(box(4mm, 40mm, 20mm), 56mm, 0mm, 4mm),
                    move(box(60mm, 6mm, 3mm), 0mm, 0mm, 20mm), move(box(60mm, 6mm, 3mm), 0mm, 34mm, 20mm));
    let cover = fuse(move(box(15mm, 31mm, 3mm), 40.9mm, 4.5mm, 14mm), move(box(15mm, 3mm, 9.9mm), 40.9mm, 4.5mm, 4.1mm));
    let back = move(rotate(m, 0, 1, 0, 90deg), 55.95mm, 20mm, 15mm);
    glue(provide(base.back, Seat { d: 1mm }, back), provide(cover.back, Seat { d: 1mm }, back));
    let servo = BODY(move(box(12mm, 12mm, 14mm), 12mm, 14mm, 4mm));
    let foot = move(m, 18mm, 20mm, 4mm);
    glue(provide(base.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
    emit assembly(base, cover, servo);
",
    );
    assert_eq!(order.order, [0, 1, 2]);
    let at = |what: &str| {
        text.find(what)
            .unwrap_or_else(|| panic!("no {what}: {text}"))
    };
    assert!(at("Bond `cover`") < at("Bond `servo` to `base`"), "{text}");
}

// Value: protects=a bolt goes in past the bought body on the part it is screwed into, with room for its
// tool; fails_when=the body is no obstacle to hardware (ORDERED under an arm over the head);
// why_new=as above; seam=none; no_claim=a bolt into the bought body itself (cli_rigid_paths)
#[test]
fn a_bolt_goes_in_past_a_bought_body() {
    // The body's foot is caught in a chamber of the base: it stays whatever comes.
    let with_the_arm_at = |y: &str| {
        let main = "    let neck = move(box(6.4mm, 10.4mm, 8mm), 23.8mm, 14.8mm, 4mm);
    let chamber = move(box(12.4mm, 14.4mm, 3.4mm), 20.8mm, 12.8mm, 2.8mm);
    let tap = move(cylinder(2.5mm, 9mm, z), 10mm, 20mm, 1mm);
    let base = cut(box(40mm, 40mm, 10mm), fuse(neck, chamber, tap));
    let plate = cut(move(box(20mm, 40mm, 4mm), 0mm, 0mm, 10mm), move(cylinder(3.4mm, 6mm, z), 10mm, 20mm, 9mm));
    let head = move(cylinder(3mm, 1mm, z), 10mm, 20mm, 10mm);
    bolt(provide(base.tap, Seat { d: 3mm }, head), provide(plate.hole, Seat { d: 3mm }, head), cap_screw(M3, 8));
    let servo = BODY(fuse(move(box(12mm, 14mm, 3mm), 21mm, 13mm, 3mm), move(box(6mm, 10mm, 26mm), 24mm, 15mm, 4mm),
                          move(box(28mm, 6mm, 4mm), 2mm, ARM, 26mm)));
    let foot = move(m, 27mm, 20mm, 3mm);
    glue(provide(base.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
    emit assembly(base, plate, servo);
";
        let src = written(&main.replace("ARM", y), true);
        let (order, _) = mounted_by(&src, OrderSearch::Pruned);
        let (reference, _) = mounted_by(&src, OrderSearch::Exhaustive);
        assert_eq!(order, reference);
        order
    };
    // (Caught, it is no part that could be put in: the machine is ordered with it on the base.)
    let beside = with_the_arm_at("26mm");
    assert!(beside.is_ordered(), "{}", beside.detail);
    let over = with_the_arm_at("17mm");
    assert_eq!(says(&over), Says::NotFound, "{}", over.detail);
    let why = "`servo` (part #2) is in the way of its tool";
    assert!(over.detail.contains(why), "{}", over.detail);
}

// Value: protects=a part moved aside so that it comes out takes the bought body on it along: a board
// that is lifted off its rest under a roof; fails_when=the maneuver moves the board out from under the
// body, or sweeps the board alone; why_new=as above; seam=none
#[test]
fn a_board_is_lifted_with_the_bought_body_on_it() {
    // The body lies in a pocket of the board, `top` high; the board has to rise 3 mm, the roof is at 23.
    let board = |top: &str| {
        let main = "    let ledge = cut(move(box(40mm, 30mm, 10mm), 10mm, 5mm, 4mm), move(cylinder(5mm, 4mm, z), 30mm, 20mm, 10.5mm));
    let post = move(box(4mm, 4mm, 19mm), 0mm, 0mm, 4mm);
    let frame = fuse(box(60mm, 40mm, 4mm), ledge, post, move(post, 56mm, 0mm, 0mm), move(post, 0mm, 36mm, 0mm),
                     move(post, 56mm, 36mm, 0mm), move(box(60mm, 40mm, 4mm), 0mm, 0mm, 23mm));
    let flat = cut(move(box(30mm, 20mm, 4mm), 15mm, 10mm, 14mm), move(box(8.4mm, 8.4mm, 2mm), 25.8mm, 15.8mm, 16.5mm));
    let board = fuse(flat, move(cylinder(4mm, 3mm, z), 30mm, 20mm, 11mm));
    let seat = move(cylinder(1mm, 0.2mm, z), 30mm, 20mm, 14mm);
    rest(provide(frame.seat, Seat { d: 1mm }, seat), provide(board.foot, Seat { d: 1mm }, seat));
    let servo = BODY(move(box(8mm, 8mm, TOP - 16.5mm), 26mm, 16mm, 16.5mm));
    let foot = move(m, 30mm, 20mm, 16.5mm);
    glue(provide(board.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
    emit assembly(frame, board, servo);
";
        main.replace("TOP", top)
    };
    // (What is nested in the board goes along as what is glued to it does.)
    let nested = board("19.5mm").replace("glue(provide(board.servo", "nest(provide(board.servo");
    let (nested, _) = mounted_by(&written(&nested, true), OrderSearch::Pruned);
    assert!(nested.is_ordered(), "{}", nested.detail);
    assert_eq!(
        (nested.maneuvers.len(), &nested.order[..]),
        (1, &[0, 1][..])
    );
    let board = |top: &str| agreed_pruned(&board(top));
    let low = board("19.5mm");
    assert!(low.is_ordered(), "{}", low.detail);
    assert_eq!(low.maneuvers.len(), 1, "{low:#?}");
    assert_eq!(low.order, [0, 1]);
    let high = board("22mm");
    assert_eq!(says(&high), Says::NotFound, "{}", high.detail);
}

// Value: protects=a bought body that was moved aside with its part and turns out to go on later goes on
// where that stands, and is moved home with it; fails_when=the step puts it at its final place while the
// board still stands 3 mm higher, and the last step moves the board alone; why_new=a body was set apart
// before any part was moved; seam=none
#[test]
fn a_bought_body_set_apart_on_a_lifted_board_is_lowered_with_it() {
    // The board has to rise for the key under it, whose bump is in a dent of the board; it leaves through
    // the front, which is too low for the body, and that through the roof.
    let main = |bump: &str| {
        "    let walls = fuse(move(box(4mm, 60mm, 40mm), 0mm, 0mm, 0mm), move(box(4mm, 60mm, 40mm), 76mm, 0mm, 0mm), move(box(80mm, 4mm, 40mm), 0mm, 56mm, 0mm),
                     move(box(80mm, 60mm, 4mm), 0mm, 0mm, 36mm), move(box(80mm, 4mm, 14mm), 0mm, 0mm, 26mm));
    let slot = fuse(move(box(10mm, 9mm, 12mm), 72mm, 17.5mm, 8.5mm), move(box(42mm, 4mm, 6mm), 19mm, 20mm, 10mm));
    let holes = fuse(move(box(12mm, 12mm, 10mm), 34mm, 24mm, 33mm), move(cylinder(5mm, 5mm, z), 40mm, 30mm, 10.5mm), slot);
    let frame = cut(fuse(box(80mm, 60mm, 4mm), move(box(40mm, 30mm, 10mm), 20mm, 15mm, 4mm), walls), holes);
    let key = fuse(move(box(36mm, 3.6mm, 3.6mm), 22mm, 20.2mm, 10.2mm), move(box(3mm, 3mm, BUMP), 30mm, 20.5mm, 12.8mm));
    let board = cut(fuse(move(box(30mm, 20mm, 5mm), 25mm, 19mm, 14mm), move(cylinder(4mm, 4mm, z), 40mm, 30mm, 11mm)), move(box(4mm, 4mm, 3.6mm), 29.5mm, 20mm, 13.9mm));
    let servo = BODY(move(box(8mm, 8mm, 10mm), 36mm, 26mm, 19mm));
    let a = move(m, 50mm, 22mm, 10.1mm);
    glue(provide(frame.a, Seat { d: 1mm }, a), provide(key.a, Seat { d: 1mm }, a));
    let b = move(m, 40mm, 30mm, 14mm);
    rest(provide(frame.b, Seat { d: 1mm }, b), provide(board.b, Seat { d: 1mm }, b));
    let c = move(m, 40mm, 30mm, 19mm);
    glue(provide(board.c, Seat { d: 1mm }, c), provide(servo.c, Seat { d: 1mm }, c));
    emit assembly(frame, key, board, servo);
"
    .replace("BUMP", bump)
    };
    let mounted = |bump: &str| mounted_by(&written(&main(bump), true), OrderSearch::Pruned);
    let (order, text) = mounted("4.1mm");
    assert_eq!(order.order, [0, 2, 3, 1], "{}", order.detail);
    let moved: Vec<&[usize]> = order.maneuvers.iter().map(|mv| &mv.members[..]).collect();
    assert_eq!(moved, [[2, 3]], "{text}");
    let says = |part: &str, what: &str| {
        let line = text.lines().find(|l| l.contains(part));
        assert!(line.is_some_and(|l| l.contains(what)), "{what}: {text}");
    };
    says("Bond `servo`", "It goes in 3 mm above its final place");
    says("Move ", "`board`, `servo` together 3 mm down");
    // (0.1 mm higher than 3 mm let it through: 0.9 mm³ would be in the way. So the board rises farther.)
    let (order, text) = mounted("4.3mm");
    assert_eq!(order.order, [0, 2, 3, 1], "{}", order.detail);
    assert!(
        text.contains("`board`, `servo` together 4 mm down"),
        "{text}"
    );
}

// Value: protects=bought bodies that are bolted to each other come apart where a part between them needs
// it, their bolts taken out first and put in last, as own ones do; and a bolt that becomes one to put in
// has to reach its thread; fails_when=two bought bodies with their bolts are one lump for good (NO-ORDER for
// a shim between them), or they are taken apart past bolts nobody looked at (ORDERED with one that is too
// short); why_new=a bought body was set apart with all that is fixed to it; seam=none
#[test]
fn bought_bodies_come_apart_past_their_own_bolts() {
    let bolts = |a: &str, b: &str, at: &[[&str; 3]], length: u32| -> String {
        let bolt = |(i, [x, y, z]): (usize, &[&str; 3])| {
            format!(
                "    let s{i} = move(cylinder(3mm, 1mm, z), {x}, {y}, {z});
    bolt(provide({a}.s{i}, Seat {{ d: 3mm }}, s{i}), provide({b}.s{i}, Seat {{ d: 3mm }}, s{i}), cap_screw(M3, {length}));\n"
            )
        };
        at.iter().enumerate().map(bolt).collect()
    };
    let shim = "    let plate = move(box(60mm, 60mm, 6mm), -30mm, -30mm, 0mm);
    let taps = fuse(move(cylinder(2.5mm, 12mm, z), 15mm, 15mm, 15mm), move(cylinder(2.5mm, 12mm, z), -15mm, -15mm, 15mm));
    let low = BODY(cut(move(box(40mm, 40mm, 20mm), -20mm, -20mm, 6mm), taps));
    let shim = move(box(20mm, 20mm, 3mm), -10mm, -10mm, 26mm);
    let holes = fuse(move(cylinder(3.4mm, 12mm, z), 15mm, 15mm, 25mm), move(cylinder(3.4mm, 12mm, z), -15mm, -15mm, 25mm));
    let high = BODY(cut(move(box(40mm, 40mm, 7mm), -20mm, -20mm, 26mm), fuse(move(box(20.4mm, 20.4mm, 3.2mm), -10.2mm, -10.2mm, 25.9mm), holes)));
    let a = move(m, 0mm, 0mm, 6mm);
    glue(provide(plate.a, Seat { d: 1mm }, a), provide(low.a, Seat { d: 1mm }, a));
    let b = move(m, 0mm, 0mm, 26mm);
    glue(provide(low.b, Seat { d: 1mm }, b), provide(shim.b, Seat { d: 1mm }, b));
";
    let at = [["15mm", "15mm", "26mm"], ["-15mm", "-15mm", "26mm"]];
    let shim = format!(
        "{shim}{}    emit assembly(plate, low, shim, high);\n",
        bolts("low", "high", &at, 12)
    );
    let (order, text) = agreed(&shim);
    assert_eq!(order.order, [0, 1, 2, 3], "{}", order.detail);
    assert!(
        text.contains("5. Put in 2 x ISO 4762 M3x12 and tighten"),
        "{text}"
    );
    // The cover of `a_bought_body_that_can_go_on_later_does`, the body behind it of two pieces: the upper
    // one alone is too high for the cover.
    let covered = |length: u32| {
        let main = "    let rail = move(box(60mm, 4mm, 20mm), 0mm, 0mm, 4mm);
    let base = fuse(box(60mm, 40mm, 4mm), rail, move(rail, 0mm, 36mm, 0mm), move(box(4mm, 40mm, 20mm), 56mm, 0mm, 4mm),
                    move(box(60mm, 6mm, 3mm), 0mm, 0mm, 20mm), move(box(60mm, 6mm, 3mm), 0mm, 34mm, 20mm));
    let cover = fuse(move(box(15mm, 31mm, 3mm), 40.9mm, 4.5mm, 14mm), move(box(15mm, 3mm, 9.9mm), 40.9mm, 4.5mm, 4.1mm));
    let back = move(rotate(m, 0, 1, 0, 90deg), 55.95mm, 20mm, 15mm);
    glue(provide(base.back, Seat { d: 1mm }, back), provide(cover.back, Seat { d: 1mm }, back));
    let servo = BODY(cut(move(box(12mm, 12mm, 6mm), 12mm, 14mm, 4mm), move(cylinder(2.5mm, 8mm, z), 18mm, 20mm, 4.5mm)));
    let head = BODY(cut(move(box(12mm, 12mm, 8mm), 12mm, 14mm, 10mm), fuse(move(cylinder(3.4mm, 20mm, z), 18mm, 20mm, 5mm), move(cylinder(6.5mm, 10mm, z), 18mm, 20mm, 17mm))));
    let foot = move(m, 14mm, 16mm, 4mm);
    glue(provide(base.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
";
        let bolt = bolts("servo", "head", &[["18mm", "20mm", "10mm"]], length);
        format!("{main}{bolt}    emit assembly(base, cover, servo, head);\n")
    };
    let (order, text) = mounted_by(&written(&covered(12), true), OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}", order.detail);
    let step = order.hardware.iter().find(|h| h.members == [2, 3]);
    assert!(
        step.is_some_and(|h| (h.engaged - 5.0).abs() < 1e-4),
        "{order:?}"
    );
    assert!(
        text.contains("Put in 1 x ISO 4762 M3x12 and tighten"),
        "{text}"
    );
    let (order, _) = mounted_by(&written(&covered(6), true), OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    let why = "`ISO 4762 M3x6` does not reach its thread";
    assert!(order.detail.contains(why), "{}", order.detail);
}

// Value: protects=bought bodies that go on in a step of their own are led as far as the last of them has to
// go; fails_when=the way of the first one is measured with the first one alone, so that the others stop
// inside the machine before what they do not pass (a wide foot far below a slot); why_new=a way was as long
// as the body that is on its part from the start needs; seam=none; no_claim=how long a way is
#[test]
fn a_bought_pair_is_led_out_as_far_as_its_second_body_reaches() {
    let mut draw = Draw(11);
    for low in [
        -20.0,
        draw.between(-70.0, -45.0),
        draw.between(-100.0, -70.0),
    ] {
        // The rod hangs in the head, caught there, and its foot far below the base. Up it does not get
        // through the slot; to the open side of that it does.
        let main = format!(
            "    let slot = move(box(5mm, 40mm, 30mm), -2.5mm, -37.5mm, -7mm);
    let base = cut(move(box(60mm, 60mm, 5mm), -30mm, -30mm, -5mm), slot);
    let post = cut(move(box(20mm, 20mm, 20mm), -10mm, -10mm, 0mm), slot);
    let head = BODY(cut(move(box(20mm, 20mm, 10mm), -10mm, -10mm, 20mm), fuse(move(cylinder(8mm, 4mm, z), 0mm, 0mm, 23mm), move(cylinder(4.4mm, 5mm, z), 0mm, 0mm, 19mm))));
    let rod = BODY(fuse(move(cylinder(7.6mm, 3.4mm, z), 0mm, 0mm, 23.3mm), move(cylinder(4mm, {:.4}mm, z), 0mm, 0mm, {low:.4}mm), move(box(12mm, 12mm, 2mm), -6mm, -6mm, {low:.4}mm)));
    let a = move(m, 9mm, 9mm, 0mm);
    glue(provide(base.a, Seat {{ d: 1mm }}, a), provide(post.a, Seat {{ d: 1mm }}, a));
    let b = move(m, 9mm, 9mm, 20mm);
    glue(provide(post.b, Seat {{ d: 1mm }}, b), provide(head.b, Seat {{ d: 1mm }}, b));
    let c = move(rotate(m, 1, 0, 0, 90deg), 0mm, 0mm, 23.3mm);
    glue(provide(head.c, Seat {{ d: 1mm }}, c), provide(rod.c, Seat {{ d: 1mm }}, c));
    emit assembly(base, post, head, rod);
",
            24.0 - low
        );
        let (order, _) = agreed_with_itself(&written(&main, true));
        assert!(order.is_ordered(), "{low}: {}", order.detail);
        let out = order.withdrawals[2].expect("the way of the head");
        assert!(out[1] < -0.99, "{low}: {out:?}");
    }
}

/// [`agreed`] without the exhaustive search, which takes a part out along straight ways only.
fn agreed_pruned(main: &str) -> InsertionOrder {
    let own = ordered(&written(main, false));
    let (order, _) = mounted_by(&written(main, true), OrderSearch::Pruned);
    assert_eq!(order.is_ordered(), own, "{}", order.detail);
    order
}

// Value: protects=what a link of a ride's chain carries is put onto it on the bench: a pill in a room of
// its link goes in where the mouth is high enough for it and is no order where it is not, a bought hat
// on it counts, and a bought cap that shuts it in goes on after it; fails_when=what a link carries
// simply goes along with it (ORDERED for a pill that is shut in on all sides, #76); why_new=only a
// link with a bolt on it was put together; seam=none; no_claim=how a bought body gets into its own part
#[test]
fn what_a_link_carries_is_put_onto_it() {
    let chain = include_str!("../../../examples/stand_in_chain.datum");
    let edited = |edits: &[(&str, &str)]| {
        edits.iter().fold(chain.to_string(), |src, (from, to)| {
            assert!(src.contains(from), "the example changed: {from}");
            src.replacen(from, to, 1)
        })
    };
    // On the bar of `b3` a room of 8 x 6 x 7 mm, open to one side as far up as the mouth.
    let link = "fn pod_link(j: Joint, pitch: Length, mouth: Length, lid: Length, turn: Angle) -> (Solid, Solid, Solid) {
    let (bar, rear, front) = ball_link(j, pitch);
    let top = j.mover_top + 4mm;
    let room = fuse(move(box(8mm, 6mm, 7mm), 9mm, -3mm, top + 1mm), move(box(8mm, 6mm, mouth), 9mm, -1mm, top + 1mm));
    let walls = cut(move(box(10mm, 8mm, 8mm + lid), 8mm, -4mm, top), room);
    let link = fuse(bar, walls);
    provide(link.pill, Seat { d: 1mm }, move(rotate(cylinder(1mm, 1mm, datum_z()), 1, 0, 0, turn), 13mm, 0mm, top + 2mm));
    provide(link.cap, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 8.5mm, -3.5mm, top + 8mm));
    return (link, rear, front);
}

fn main() {";
    let pod = |mouth: &str, lid: &str, turn: &str, more: &str, on_it: &str| {
        let made = format!("let (b3, b3r, b3f) = pod_link(j, pitch, {mouth}, {lid}, {turn});");
        // (What sits in a dent of the pill, 1 mm deep, comes out with it alone.)
        let dent = match more.contains("hat") {
            true => "move(box(4.2mm, 4.2mm, 2mm), 10.9mm, -2.1mm, top + 5.05mm)",
            false => "move(box(1mm, 1mm, 1mm), 9mm, -3mm, top + 5.5mm)",
        };
        let more = format!(
            "    let top = j.mover_top + 4mm;
    let pill = cut(move(box(7.6mm, 5.6mm, 5mm), 9.2mm, -2.8mm, top + 1.05mm), {dent});
    glue(b3.pill, provide(pill.pill, Seat {{ d: 1mm }}, move(rotate(cylinder(1mm, 1mm, datum_z()), 1, 0, 0, {turn}), 13mm, 0mm, top + 2mm)));
{more}
    let track = base("
        );
        let carried = format!("assembly(track, post, a0, b1, a2, b3, {on_it}, a4");
        let src = edited(&[
            ("fn main() {", link),
            ("let (b3, b3r, b3f) = ball_link(j, pitch);", &made),
            ("    let track = base(", &more),
            ("assembly(track, post, a0, b1, a2, b3, a4", &carried),
        ]);
        mounted_by(&src, OrderSearch::Pruned)
    };
    let hat = "    let hat = reference(move(box(4mm, 4mm, 2mm), 11mm, -2mm, top + 5.05mm));
    let on = move(cylinder(1mm, 1mm, datum_z()), 13mm, 0mm, top + 5.05mm);
    glue(provide(pill.hat, Seat { d: 1mm }, on), provide(hat.pill, Seat { d: 1mm }, on));";
    let cap = "    let cap = reference(move(box(10mm, 8mm, 1mm), 8mm, -4mm, top + 8mm));
    attach(b3.cap, provide(cap.link, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 8.5mm, -3.5mm, top + 8mm)));";
    std::thread::scope(|s| {
        s.spawn(|| {
            let (order, _) = pod("5.6mm", "1mm", "90deg", "", "pill");
            assert!(order.is_ordered(), "{}", order.detail);
        });
        for (mouth, more, on_it) in [("4mm", "", "pill"), ("5.6mm", hat, "pill, hat")] {
            s.spawn(move || {
                let (order, _) = pod(mouth, "1mm", "90deg", more, on_it);
                assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
                let why = "`pill` (part #6) cannot be put onto its link `b3` (part #5)";
                assert!(order.detail.contains(why), "{}", order.detail);
            });
        }
        s.spawn(|| {
            let (order, _) = pod("4mm", "0mm", "0deg", cap, "pill, cap");
            assert!(order.is_ordered(), "{}", order.detail);
            let at = |m: usize| order.order.iter().position(|&x| x == m);
            assert!(at(6).is_some() && at(6) < at(7), "{:?}", order.order);
        });
    });
}

// Value: protects=the parts of a group that is marked `reference(…)` as a whole are bought, and `attach` on the group
// fixes each of them (#378); fails_when=the mark stays on the `union`, so its parts are loose, or are mounted like
// parts that are made; why_new=only a mark on the member itself was; seam=the order and its words
#[test]
fn the_parts_of_a_group_marked_as_a_whole_are_bought_and_attached_with_it() {
    let source = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let base = box(80mm, 40mm, 5mm);
    let lid = move(box(20mm, 20mm, 5mm), 0mm, 0mm, 5mm);
    let low = move(box(100mm, 100mm, 5mm), 0mm, 0mm, -5mm);
    let field = reference(union(low, move(box(100mm, 100mm, 5mm), 0mm, 0mm, 10mm)));
    let a = move(m, 10mm, 10mm, 5mm);
    glue(provide(base.a, Seat { d: 1mm }, a), provide(lid.a, Seat { d: 1mm }, a));
    let b = move(m, 10mm, 10mm, 0mm);
    attach(provide(base.b, Seat { d: 1mm }, b), provide(field.b, Seat { d: 1mm }, b));
    emit assembly(base, lid, field);
}
"#;
    let compiled = datum_core::pipeline::compile(source);
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    let design = compiled.design.expect("design");
    let graph = build_graph(&design);
    let bought: Vec<bool> = (graph.parts.iter())
        .map(|p| design.is_reference(p.shape))
        .collect();
    assert_eq!(bought, [false, false, true, true]);
    let joined: Vec<(usize, usize)> = graph.edges.iter().map(|e| (e.a, e.b)).collect();
    assert_eq!(joined, [(0, 1), (0, 2), (0, 3)]);
    let loose = datum_core::assembly::loose_parts(&design, &graph, &solve(&design, &graph));
    assert!(!loose.has_loose(), "{loose:?}");
    let (order, text) = mounted_by(source, OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}", order.detail);
    assert!(!text.contains("part #"), "{text}");
}

// Value: protects=a step that fastens a part to a bought one says it, with the joint and both names (#199);
// fails_when=a joint to a member without a step of its own is left out; why_new=only the bought part's own
// joint to a made one was said; seam=the words of the order
#[test]
fn a_step_says_that_its_part_is_fastened_to_a_bought_one() {
    let source = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let base = box(80mm, 40mm, 5mm);
    let plate = move(box(30mm, 30mm, 5mm), 5mm, 5mm, 5mm);
    let servo = reference(move(box(10mm, 10mm, 20mm), 15mm, 15mm, 10mm));
    let horn = move(box(30mm, 6mm, 3mm), 5mm, 17mm, 30mm);
    let a = move(m, 20mm, 20mm, 5mm);
    glue(provide(base.a, Seat { d: 1mm }, a), provide(plate.a, Seat { d: 1mm }, a));
    let b = move(m, 20mm, 20mm, 10mm);
    glue(provide(plate.b, Seat { d: 1mm }, b), provide(servo.b, Seat { d: 1mm }, b));
    let c = move(m, 20mm, 20mm, 30mm);
    glue(provide(servo.c, Seat { d: 1mm }, c), provide(horn.c, Seat { d: 1mm }, c));
    emit assembly(base, plate, horn, servo);
}
"#;
    let (order, text) = mounted_by(source, OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}", order.detail);
    for said in [
        "Bond `horn` to `servo` with adhesive",
        "`plate` is also joined to `servo`",
    ] {
        let has = text.to_lowercase().contains(&said.to_lowercase());
        assert!(has, "{said}\n{text}");
    }
}

// Value: protects=every joint to a bought part is said once, also that of the base to one and that between two
// bought ones; fails_when=the step that has no joint of its own to say (the base) or no step at all (bought to
// bought) leaves it out; why_new=only the joint of a mounted part to a bought one was asked for;
// seam=Writer::joins_brought; no_claim=the order, and pre-assembled groups (mounting.rs)
#[test]
fn the_joints_of_the_base_and_between_bought_parts_are_said() {
    let source = |servo: &str, members: &str| {
        format!(
            r#"
struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let plate = move(box(30mm, 30mm, 5mm), 5mm, 5mm, 5mm);
    let horn = move(box(30mm, 6mm, 3mm), 5mm, 17mm, 30mm);
    let b = move(m, 20mm, 20mm, 10mm);
    let u = move(m, 20mm, 20mm, 20mm);
    let c = move(m, 20mm, 20mm, 30mm);
    {servo}
    emit assembly({members});
}}
"#
        )
    };
    let one = "let servo = reference(move(box(10mm, 10mm, 20mm), 15mm, 15mm, 10mm));
    glue(provide(plate.b, Seat { d: 1mm }, b), provide(servo.b, Seat { d: 1mm }, b));
    glue(provide(servo.c, Seat { d: 1mm }, c), provide(horn.c, Seat { d: 1mm }, c));";
    let two = "let lower = reference(move(box(10mm, 10mm, 10mm), 15mm, 15mm, 10mm));
    let upper = reference(move(box(10mm, 10mm, 10mm), 15mm, 15mm, 20mm));
    glue(provide(plate.b, Seat { d: 1mm }, b), provide(lower.b, Seat { d: 1mm }, b));
    glue(provide(lower.u, Seat { d: 1mm }, u), provide(upper.u, Seat { d: 1mm }, u));
    glue(provide(upper.c, Seat { d: 1mm }, c), provide(horn.c, Seat { d: 1mm }, c));";
    let on_a_base = format!(
        "{two}
    let base = box(80mm, 40mm, 5mm);
    let a = move(m, 20mm, 20mm, 5mm);
    glue(provide(base.a, Seat {{ d: 1mm }}, a), provide(plate.a, Seat {{ d: 1mm }}, a));"
    );
    let cases: [(&str, &str, &[&str]); 3] = [
        (
            one,
            "plate, horn, servo",
            &[
                "Place `plate` (the base). Bond `servo` to `plate` with adhesive.",
                "Bond `horn` to `servo`",
            ],
        ),
        (
            two,
            "plate, horn, lower, upper",
            &[
                "Bond `lower` to `plate` with adhesive. Bond `upper` to `lower` with adhesive.",
                "Bond `horn` to `upper`",
            ],
        ),
        (
            &on_a_base,
            "base, plate, horn, lower, upper",
            &[
                "`plate` is also joined to `lower`",
                "`lower` is also joined to `upper`",
                "Bond `horn` to `upper`",
            ],
        ),
    ];
    for (servo, members, said) in cases {
        let (order, text) = mounted_by(&source(servo, members), OrderSearch::Pruned);
        assert!(order.is_ordered(), "{}", order.detail);
        for said in said {
            assert_eq!(text.matches(said).count(), 1, "{said}\n{text}");
        }
    }
}

/// A base in a closed case (its room is 70 x 50 x 28 mm), held in there by a bolt, and a lid of 60 x 40 x 15 mm on
/// it, which covers the bolt; over the bolt the roof has a hole for the key. Where the head is not `sunk`
/// into the base it stands 3 mm into a pocket of the lid, which has to be lifted over it. `open`: what else is
/// cut out of the case; `more`: more lines, and `members` for them.
fn in_a_case(sunk: bool, open: &str, more: &str, members: &str) -> String {
    let open = match open {
        "" => String::new(),
        open => format!(", {open}"),
    };
    let (depth, long) = if sunk { ("1.8mm", 8) } else { ("5.5mm", 10) };
    written(
        &format!(
            "    let sunk = fuse(move(cylinder(3.4mm, 7mm, z), 30mm, 20mm, -1mm), move(cylinder(6.6mm, 5mm, z), 30mm, 20mm, {depth}));
    let base = cut(box(60mm, 40mm, 5mm), sunk);
    let lid = cut(move(box(60mm, 40mm, 15mm), 0mm, 0mm, 5mm), move(cylinder(12mm, 14mm, z), 30mm, 20mm, 4mm));
    let on = move(m, 55mm, 5mm, 5mm);
    glue(provide(base.lid, Seat {{ d: 1mm }}, on), provide(lid.base, Seat {{ d: 1mm }}, on));
    let tap = move(cylinder(2.5mm, 9mm, z), 30mm, 20mm, -8.5mm);
    let key = move(cylinder(20mm, 90mm, z), 30mm, 20mm, 20mm);
    let room = fuse(move(box(70mm, 50mm, 28mm), -5mm, -5mm, 0mm), tap, key{open});
    let case = BODY(cut(move(box(90mm, 70mm, 43mm), -15mm, -15mm, -10mm), room));
    let at = move(cylinder(3mm, 1mm, z), 30mm, 20mm, 0mm);
    bolt(provide(case.foot, Seat {{ d: 3mm }}, at), provide(base.foot, Seat {{ d: 3mm }}, at), cap_screw(M3, {long}));
    let fix = move(m, 50mm, 5mm, 0mm);
    attach(provide(base.fix, Seat {{ d: 1mm }}, fix), provide(case.fix, Seat {{ d: 1mm }}, fix));
{more}    place(case);
    emit assembly(base, lid{members}, case);
"
        ),
        true,
    )
}

/// An opening of the case toward +X, `wide` along Y from `y` on, up to `high` over its floor.
fn window(wide: &str, y: &str, high: &str) -> String {
    format!("move(box(60mm, {wide}, {high}), 50mm, {y}, 0mm)")
}

/// The order of `src` with the number of parts and of pieces of hardware that are in when the machine is set
/// into its place, and its steps.
fn set_in(src: &str) -> (InsertionOrder, [usize; 2], Vec<String>) {
    let (order, text) = mounted_by(src, OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}\n{src}", order.detail);
    let at = order.in_place.expect("something goes into the place");
    let steps: Vec<String> = text.lines().map(str::to_string).collect();
    let set = steps
        .iter()
        .filter(|s| s.contains("Set the machine"))
        .count();
    assert_eq!(set, 1, "{text}");
    (order, [at.members, at.hardware], steps)
}

/// Which of the `steps` says `what`.
fn step(steps: &[String], what: &str) -> usize {
    let found = steps.iter().position(|s| s.contains(what));
    found.unwrap_or_else(|| panic!("no step says {what:?}: {steps:#?}"))
}

// Value: protects=the machine of #375: a lid over the bolt that holds the base in its case has to go through the
// case after it: not through a roof, nor through an opening in the side that is 1 mm too narrow; through one that is
// large enough, or open above, it goes in after the bolt; fails_when=the place is out of the way of what goes in after a bolt into it (ORDERED,
// all four); why_new=only the bolt itself met the place; seam=none
#[test]
fn what_covers_a_bolt_into_the_place_goes_in_past_that() {
    for open in [String::new(), window("39mm", "0.5mm", "28mm")] {
        let src = in_a_case(false, &open, "", "");
        let (order, _) = mounted_by(&src, OrderSearch::Pruned);
        assert_eq!(says(&order), Says::NotFound, "{open}: {}", order.detail);
        let why = "`lid` (part #1), in the way of `ISO 4762 M3x10`, would have to go in after that, when the machine \
                   stands in its place (`place`): `case` (part #2) is in its way then";
        assert!(order.detail.contains(why), "{open}: {}", order.detail);
        assert_eq!(order.in_place, None);
    }
    for open in [
        "move(box(62mm, 42mm, 90mm), -1mm, -1mm, 0mm)",
        &window("44mm", "-2mm", "28mm"),
    ] {
        let (order, at, steps) = set_in(&in_a_case(false, open, "", ""));
        assert_eq!((&order.order[..], at), (&[0, 1][..], [1, 0]), "{open}");
        let told = "it stands there when `lid` (part #1) goes in, past all of that";
        assert!(order.detail.ends_with(told), "{}", order.detail);
        let all = [
            "Set the machine",
            "Put in 1 x ISO 4762 M3x10",
            "Bond `lid` to `base`",
        ];
        let all = all.map(|what| step(&steps, what));
        assert!(all.is_sorted(), "{steps:#?}");
    }
}

// Value: protects=where a key reaches the bolt through the lid the machine is put together outside, and the bolt goes
// in last, through whatever the place is closed by; fails_when=the bolt goes in as soon as its two parts are
// there, so that the lid would go in after it; why_new=it did; seam=none
#[test]
fn a_bolt_into_the_place_goes_in_last_where_it_can() {
    let src = in_a_case(false, "", "", "");
    let through = src.replace(
        "move(cylinder(12mm, 14mm, z), 30mm, 20mm, 4mm)",
        "move(cylinder(12mm, 24mm, z), 30mm, 20mm, 4mm)",
    );
    assert_ne!(src, through);
    let (order, _) = agreed_with_itself(&through);
    assert!(
        order
            .detail
            .ends_with("how it gets in there is not searched"),
        "{}",
        order.detail
    );
    let (order, at, steps) = set_in(&through);
    assert_eq!((&order.order[..], at), (&[0, 1][..], [2, 0]));
    let all = [
        "Bond `lid` to `base`",
        "Set the machine",
        "Put in 1 x ISO 4762 M3x10",
    ];
    let all = all.map(|what| step(&steps, what));
    assert!(all.is_sorted(), "{steps:#?}");
}

// Value: protects=only what is in the way of a bolt into the place goes in after it, with what is mounted on that,
// also where that has a way with a corner alone; fails_when=every part that can leaves the place before the bolt;
// why_new=nothing had to choose; seam=none
#[test]
fn as_little_as_needed_goes_in_after_a_bolt_into_the_place() {
    let knob = "    let knob = move(cylinder(10mm, 5mm, z), 30mm, 20mm, 20mm);
    let top = move(m, 30mm, 20mm, 20mm);
    glue(provide(lid.knob, Seat { d: 1mm }, top), provide(knob.lid, Seat { d: 1mm }, top));
";
    let ear = "    let ear = move(box(3mm, 10mm, 4mm), 60mm, 15mm, 0mm);
    let side = move(rotate(m, 0, 1, 0, 90deg), 60mm, 20mm, 2mm);
    glue(provide(base.ear, Seat { d: 1mm }, side), provide(ear.base, Seat { d: 1mm }, side));
";
    let wide = "move(box(70mm, 50mm, 90mm), -5mm, -5mm, 0mm)";
    let (order, at, _) = set_in(&in_a_case(
        false,
        wide,
        &format!("{knob}{ear}"),
        ", knob, ear",
    ));
    assert_eq!((&order.order[..], at), (&[0, 3, 1, 2][..], [2, 0]));
    // The lid is lifted over the head and goes through the side then; the ear could go out there straight.
    let side = window("44mm", "-2mm", "28mm");
    let (order, at, _) = set_in(&in_a_case(false, &side, ear, ", ear"));
    assert_eq!((&order.order[..], at), (&[0, 2, 1][..], [2, 0]));
}

// Value: protects=a place of several bodies is there as a whole from the first bolt into one of them on, with the
// bolts that hold it together: a beam over the lid, and the head of such a bolt in the way of the lid, keep it out;
// fails_when=only the body with the thread is in the way (ORDERED), or nobody counts the place's own bolts;
// why_new=no place had two bodies and a bolt; seam=none
#[test]
fn all_of_the_place_is_in_the_way_of_what_goes_in_there() {
    let wide = "move(box(70mm, 50mm, 90mm), -5mm, -5mm, 0mm)";
    // (As wide as the room but for 1 mm on every side, with a hole for the key.)
    let beam = |x: &str| {
        let more = format!(
            "    let beam = reference(move(cut(move(box(68mm, 48mm, 5mm), -4mm, -4mm, 28mm), key), {x}, 0mm, 0mm));\n    place(beam);\n"
        );
        in_a_case(false, wide, &more, ", beam")
    };
    let (order, _) = mounted_by(&beam("0mm"), OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    assert!(
        order.detail.contains("`beam` (part #2) is in its way then"),
        "{}",
        order.detail
    );
    set_in(&beam("100mm"));
    // A rail bolted down in front of the opening, 1 mm lower than the lid; the head of its bolt is 4 mm higher.
    let rail = |low: &str| {
        let more = format!(
            "    let far = move(cylinder(5mm, 1mm, z), 82mm, 20mm, {low});
    let rail = reference(cut(move(box(14mm, 120mm, 4mm), 76mm, -40mm, {low}), move(cylinder(5.5mm, 6mm, z), 82mm, 20mm, {low} - 1mm)));
    let slab = reference(cut(move(box(14mm, 120mm, 10mm), 76mm, -40mm, {low} - 10mm), move(cylinder(4.2mm, 9mm, z), 82mm, 20mm, {low} - 9mm)));
    bolt(provide(slab.rail, Seat {{ d: 5mm }}, far), provide(rail.slab, Seat {{ d: 5mm }}, far), cap_screw(M5, 10));
    attach(provide(base.slab, Seat {{ d: 5mm }}, far), provide(slab.base, Seat {{ d: 5mm }}, far));
    place(union(rail, slab));
"
        );
        in_a_case(
            true,
            &window("41mm", "-0.5mm", "21mm"),
            &more,
            ", rail, slab",
        )
    };
    let (order, _) = mounted_by(&rail("0mm"), OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    set_in(&rail("-5mm"));
}

// Value: protects=a lid of two parts, whose bolt there is no room for under the roof, goes in through the side as one
// unit, put together on the bench, after the bolt into the place; fails_when=the bench stands in the place too
// (no order), or the unit goes in before the bolt; why_new=no unit went into a place; seam=none; no_claim=a unit
// that has no way in
#[test]
fn a_unit_from_the_bench_goes_in_past_the_place() {
    let src = {
        let src = in_a_case(
            true,
            &window("41mm", "-0.5mm", "22mm"),
            "    let top = cut(move(box(60mm, 40mm, 8mm), 0mm, 0mm, 12mm), fuse(move(cylinder(3.4mm, 12mm, z), 10mm, 10mm, 11mm), move(cylinder(6.6mm, 5mm, z), 10mm, 10mm, 16mm)));
    let both = move(cylinder(3mm, 1mm, z), 10mm, 10mm, 12mm);
    bolt(provide(lid.top, Seat { d: 3mm }, both), provide(top.lid, Seat { d: 3mm }, both), cap_screw(M3, 10));
    let flat = move(m, 50mm, 30mm, 12mm);
    rest(provide(lid.flat, Seat { d: 1mm }, flat), provide(top.flat, Seat { d: 1mm }, flat));
",
            ", top",
        );
        let lid = "cut(move(box(60mm, 40mm, 15mm), 0mm, 0mm, 5mm), move(cylinder(12mm, 14mm, z), 30mm, 20mm, 4mm))";
        assert!(src.contains(lid));
        src.replace(lid, "cut(move(box(60mm, 40mm, 7mm), 0mm, 0mm, 5mm), fuse(move(cylinder(12mm, 5mm, z), 30mm, 20mm, 4mm), move(cylinder(2.5mm, 9mm, z), 10mm, 10mm, 4mm)))")
    };
    let (order, at, steps) = set_in(&src);
    assert_eq!((order.subassemblies.len(), at), (1, [1, 0]));
    let all = [
        "Set the machine",
        "Put in 1 x ISO 4762 M3x8",
        "Pre-assemble",
        "as one unit",
    ];
    let all = all.map(|what| step(&steps, what));
    assert!(all.is_sorted(), "{steps:#?}");
}

// Value: protects=a printed screw into the place is a bolt into it: what covers it goes in after it, past the place;
// one that the machine keeps in there, a stud with a collar under the base, is there before the machine, which is
// put over it, and nothing changes; fails_when=only bought bolts count (ORDERED through the roof), or the stud is
// refused; why_new=no screw went into a place; seam=none
#[test]
fn a_printed_screw_into_the_place_is_a_bolt_into_it() {
    let machine = |room: &str, below: &str, screw: &str, lid: &str| {
        let cover = "    let on = move(m, 5mm, 5mm, 5mm);
    let lid = cut(move(box(60mm, 40mm, 25mm), 0mm, 0mm, 5mm), move(cylinder(14mm, 14mm, z), 30mm, 20mm, 4mm));
    glue(provide(base.lid, Seat { d: 1mm }, on), provide(lid.base, Seat { d: 1mm }, on));
";
        let cover = if lid.is_empty() { "" } else { cover };
        written(
            &format!(
                "    let base = cut(box(60mm, 40mm, 5mm), {below});
{cover}    let tap = move(rotate(printed_thread_hole(6mm, 1mm, 5mm), 1, 0, 0, 180deg), 30mm, 20mm, 0mm);
    let room = move(box(70mm, 50mm, {room}), -5mm, -5mm, 0mm);
    let case = BODY(cut(cut(move(box(90mm, 70mm, 60mm), -15mm, -15mm, -20mm), room), tap));
    let thread = printed_thread(6mm, 1mm, 4mm);
    let s = fuse(thread, {screw});
    screw(tap, thread);
    let fix = move(m, 50mm, 5mm, 0mm);
    attach(provide(base.fix, Seat {{ d: 1mm }}, fix), provide(case.fix, Seat {{ d: 1mm }}, fix));
    place(case);
    emit assembly(base{lid}, s, case);
"
            ),
            true,
        )
    };
    let hole = "move(cylinder(6.8mm, 7mm, z), 30mm, 20mm, -1mm)";
    let head = "move(cylinder(5.2mm, 5.2mm, z), 0mm, 0mm, -5.1mm), move(cylinder(11mm, 6mm, z), 0mm, 0mm, -11mm)";
    let (order, at, steps) = set_in(&machine("65mm", hole, head, ", lid"));
    assert_eq!((&order.order[..], at), (&[0, 2, 1][..], [1, 0]));
    let all = ["Set the machine", "Screw `s` into `case`", "Bond `lid`"];
    let all = all.map(|what| step(&steps, what));
    assert!(all.is_sorted(), "{steps:#?}");
    // Under a roof.
    let (order, _) = mounted_by(&machine("35mm", hole, head, ""), OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    let why = "`s` (part #1) goes in when the machine stands in its place (`place`): `case` (part #2) is in its \
               way then";
    assert!(order.detail.contains(why), "{}", order.detail);
    // A collar of 11 mm in a room of 12 mm under the base, and the rest of the stud through that.
    let sunk = format!("fuse({hole}, move(cylinder(12mm, 4mm, z), 30mm, 20mm, -1mm))");
    let stud = "move(cylinder(5.2mm, 20.2mm, z), 0mm, 0mm, -20.1mm), move(cylinder(11mm, 2mm, z), 0mm, 0mm, -2.1mm)";
    let (order, _) = mounted_by(&machine("35mm", &sunk, stud, ""), OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}", order.detail);
    assert_eq!(order.in_place, None);
}

// Value: protects=the nut behind a panel of the place goes on when the machine stands there, and a guard that covers it
// after that, past the table; under a table that is a closed box it does not; fails_when=only bolts keep the
// machine in its place; why_new=no guard was under a table; seam=none
#[test]
fn a_nut_behind_the_place_is_put_on_there() {
    let machine = |walls: &str| {
        format!(
            "struct Seat {{ d: Length }}
struct Panel {{ d: Length, t: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let stud = fuse(box(40mm, 40mm, 5mm), move(cylinder(8mm, 14mm, z), 20mm, 20mm, -13mm));
    let foot = fuse(stud, move(box(6mm, 40mm, 40mm), 34mm, 0mm, -40mm));
    let guard = move(box(30mm, 30mm, 4mm), 4mm, 5mm, -30mm);
    let side = move(rotate(m, 0, 1, 0, 90deg), 34mm, 20mm, -28mm);
    glue(provide(foot.guard, Seat {{ d: 1mm }}, side), provide(guard.foot, Seat {{ d: 1mm }}, side));
    let slots = fuse(move(cylinder(8.4mm, 12mm, z), 20mm, 20mm, -10mm), move(box(8mm, 42mm, 12mm), 33mm, -1mm, -10mm));
    let table = reference({walls});
    let at = move(cylinder(8mm, 1mm, z), 20mm, 20mm, 0mm);
    panel_mount(provide(table.h, Panel {{ d: 8mm, t: 4mm }}, at), provide(foot.h, Panel {{ d: 8mm, t: 4mm }}, at), hex_nut(M8));
    place(table);
    emit assembly(foot, guard, table);
}}
"
        )
    };
    let top = "move(box(100mm, 100mm, 4mm), -30mm, -30mm, -4mm)";
    let (order, at, _) = set_in(&machine(&format!("cut({top}, slots)")));
    assert_eq!((&order.order[..], at), (&[0, 1][..], [1, 0]));
    let shell = "cut(move(box(100mm, 100mm, 60mm), -30mm, -30mm, -60mm), fuse(slots, move(box(90mm, 90mm, 50mm), -25mm, -25mm, -54mm)))";
    let (order, _) = mounted_by(&machine(shell), OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    let why = "cannot be put in: `table` (part #2) is in its way";
    assert!(order.detail.contains(why), "{}", order.detail);
}

// Value: protects=while a bolt into the place is in, a rail moves no body of the place: not one that rides on it, not
// one it runs over, not one glued to what rides on it; fails_when=the roof is threaded off before the lid and so
// goes on after it (ORDERED); why_new=only straight ways left the place standing; seam=none
#[test]
fn a_rail_moves_nothing_of_the_place() {
    let top = "move(box(62mm, 42mm, 90mm), -1mm, -1mm, 0mm)";
    let roofed = |rail: &str, members: &str, through: bool| {
        let more = format!(
            "    let roof = reference(cut(move(box(74mm, 54mm, 3mm), -7mm, -7mm, 34mm), move(cylinder(20mm, 9mm, z), 30mm, 20mm, 31mm)));
{rail}    place(roof);
"
        );
        let src = in_a_case(false, top, &more, members);
        if !through {
            return src;
        }
        // A hole through the lid for the key.
        let pocket = "move(cylinder(12mm, 14mm, z), 30mm, 20mm, 4mm)";
        assert!(src.contains(pocket));
        src.replace(pocket, "move(cylinder(12mm, 24mm, z), 30mm, 20mm, 4mm)")
    };
    let along = "    let path = point_path([(0mm, 20mm, 40mm), (100mm, 20mm, 40mm), (200mm, 20mm, 40mm)], (0, 0, 1));\n";
    let rides = format!("{along}    rail_along(base, provide(roof.rail, Seat {{ d: 4mm }}, on_path(m, path, 30mm)), path, 20mm, 40mm);\n");
    let runs_over = format!("{along}    rail_along(roof, provide(base.rail, Seat {{ d: 4mm }}, on_path(m, path, 30mm)), path, 20mm, 40mm);\n");
    // A sled between the lid and the roof, glued under that, on a path straight up.
    let sled = "    let sled = move(box(60mm, 40mm, 4mm), 0mm, 0mm, 30mm);
    let path = point_path([(30mm, 20mm, 0mm), (30mm, 20mm, 100mm), (30mm, 20mm, 200mm)], (0, 1, 0));
    rail_along(base, provide(sled.rail, Seat { d: 4mm }, on_path(m, path, 30mm)), path, 20mm, 40mm);
    let onroof = move(m, 5mm, 5mm, 34mm);
    glue(provide(sled.roof, Seat { d: 1mm }, onroof), provide(roof.sled, Seat { d: 1mm }, onroof));
";
    let cases = [
        (
            roofed(&rides, ", roof", false),
            "`lid` (part #1), in the way",
        ),
        (
            roofed(&runs_over, ", roof", false),
            "`lid` (part #1), in the way",
        ),
        (
            roofed(sled, ", sled, roof", true),
            "`sled` (part #2), in the way",
        ),
    ];
    for (src, who) in cases {
        let (order, _) = mounted_by(&src, OrderSearch::Pruned);
        assert_eq!(says(&order), Says::NotFound, "{}\n{src}", order.detail);
        assert!(order.detail.contains(who), "{}", order.detail);
        assert!(order.detail.contains("`roof` (part #"), "{}", order.detail);
    }
}

// Value: protects=a bolt that goes in after the one into the place comes down past the place, too, though it is not
// screwed into it: a pin of the place high over its head keeps it out; fails_when=only bolts into the place are
// swept past it (ORDERED); why_new=no second bolt went in there; seam=none
#[test]
fn every_later_lowered_bolt_comes_down_past_the_place() {
    let machine = |pin: &str| {
        format!(
            "struct Bore {{ d: Length, fit: FitClass }}
fn plate(d: Length, hole: Length, x: Length, z: Length) -> Solid {{
    let body = move(bore_hole(cylinder(d, 6mm, datum_z()), hole, datum_z()), x, 0mm, z);
    provide(body.inner, Bore {{ d: hole, fit: H12 }});
    return body;
}}
fn main() {{
    process fdm;
    let base = plate(40mm, 9mm, 0mm, 0mm);
    let table = reference(plate(80mm, 9mm, 0mm, -6mm));
    bolt(base.inner, table.inner, cap_screw(M8, 25));
    let low = plate(30mm, 3.4mm, 14mm, 17mm);
    let high = plate(30mm, 3.4mm, 14mm, 23mm);
    bolt(low.inner, high.inner, cap_screw(M3, 10));
    let ring = reference(cut(cylinder(60mm, 17mm, datum_z()), move(cylinder(44mm, 19mm, datum_z()), 0mm, 0mm, -1mm)));
    let pin = reference(move(cylinder(2mm, 5mm, datum_z()), {pin}, 0mm, 200mm));
    place(table);
    place(pin);
    emit assembly(base, ring, low, high, table, pin);
}}
"
        )
    };
    // (Over the small bolt, clear of the tool of the one into the table.)
    let (order, _) = mounted_by(&machine("14mm"), OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    let why = "`ISO 4762 M3x10` cannot be put in: `pin` (part #5) is in the way of its tool";
    assert!(order.detail.contains(why), "{}", order.detail);
    let (order, _) = mounted_by(&machine("100mm"), OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}", order.detail);
}

// Value: protects=the same where nothing has a position and the parts are lowered one by one: the bolt into the table,
// with its tool, comes down past all of the place, however high a hood of that hangs over it; a cap over the bolt
// comes down after it past a hood beside the bolt, and where a key reaches through the cap the bolt goes in last;
// fails_when=that search leaves the place out, checks the bolt only as far as its tool is long (ORDERED under a
// hood at 400 mm), or lowers the cap from under the hood; why_new=it is a search of its own; seam=none
#[test]
fn a_lowered_part_over_a_bolt_into_the_place_comes_down_past_that() {
    let machine = |deep: &str, hood: &str| {
        format!(
            "struct Bore {{ d: Length, fit: FitClass }}
fn plate(z: Length, d: Length) -> Solid {{
    let body = move(bore_hole(cylinder(d, 6mm, datum_z()), 9mm, datum_z()), 0mm, 0mm, z);
    provide(body.inner, Bore {{ d: 9mm, fit: H12 }});
    return body;
}}
fn main() {{
    process fdm;
    let base = plate(0mm, 40mm);
    let table = reference(plate(-6mm, 80mm));
    bolt(base.inner, table.inner, cap_screw(M8, 25));
    let ring = reference(cut(move(cylinder(60mm, 5mm, datum_z()), 0mm, 0mm, 0mm), move(cylinder(44mm, 9mm, datum_z()), 0mm, 0mm, -1mm)));
    let cap = cut(move(cylinder(40mm, 20mm, datum_z()), 0mm, 0mm, 6mm), move(cylinder(20mm, {deep}, datum_z()), 0mm, 0mm, 5mm));
    let hood = reference(move(box(60mm, 60mm, 5mm), {hood}));
    place(table);
    place(hood);
    emit assembly(base, ring, cap, table, hood);
}}
"
        )
    };
    for (deep, over) in [
        ("14mm", "-30mm, -30mm, 80mm"),
        ("24mm", "-30mm, -30mm, 80mm"),
        ("24mm", "-30mm, -30mm, 400mm"),
    ] {
        let (order, _) = mounted_by(&machine(deep, over), OrderSearch::Pruned);
        assert_eq!(
            says(&order),
            Says::NotFound,
            "{deep} {over}: {}",
            order.detail
        );
        let why = "`ISO 4762 M8x25` cannot be put in: `hood` (part #4) is in the way of its tool";
        assert!(order.detail.contains(why), "{}", order.detail);
    }
    // (Over the rim of the cap, clear of the bolt and its tool.)
    let (order, _) = mounted_by(&machine("14mm", "12mm, -30mm, 80mm"), OrderSearch::Pruned);
    assert_eq!(says(&order), Says::NotFound, "{}", order.detail);
    let why = "`cap` (part #2), in the way of `ISO 4762 M8x25`, would have to go in after that, when the machine \
               stands in its place (`place`): `hood` (part #4) is in its way then";
    assert!(order.detail.contains(why), "{}", order.detail);
    let beside = "100mm, -30mm, 80mm";
    for (deep, members) in [("14mm", 1), ("24mm", 2)] {
        let src = machine(deep, beside);
        let compiled = datum_core::pipeline::compile(&src);
        let d = datum_core::mechanism::check_view(&compiled.design.expect("design"));
        let graph = build_graph(&d);
        let (order, _) = agreed_with_itself(&src);
        assert!(order.is_ordered(), "{}", order.detail);
        // (What is bought has a step in this search, and none in the instructions.)
        let order = order.without_environment(&d, &graph);
        assert_eq!(order.order, [0, 2]);
        let at = order.in_place.expect("a bolt into the place");
        assert_eq!((at.members, at.hardware), (members, 0), "{deep}");
    }
}
