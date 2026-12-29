//! What is fastened from the far side of the place the machine stands in (`place(…)`), on the kernel. Each machine
//! is one whose answer is known from how it is made: what comes along when it is lifted, pushed or unhooked out of its
//! place, and what is on the other side of a table or a wall and can only be brought there once the machine stands.
mod common;

use common::bolts::Random;
use common::orders::{says, Says};
use datum_core::assembly::{build_graph, member_display_names, solve};
use datum_core::insertion::{solve_order_with_search, OrderSearch};
use datum_occt::OcctBackend;

/// How a machine gets into its place.
#[derive(Clone, Debug, PartialEq)]
enum Goes {
    /// As one, put together outside.
    AsOne,
    /// Without these parts, which go in there, in this order.
    Then(&'static [&'static str]),
    /// No way is found for this part.
    NotWith(&'static str),
}
use Goes::{AsOne, NotWith, Then};

/// What is said of a design.
struct Found {
    says: Says,
    detail: String,
    /// What goes in when the machine stands in its place, in that order; `None`: it is set in as one.
    there: Option<Vec<String>>,
    /// What lies in that before, in the order in which it is laid there.
    first: Vec<String>,
    /// The mounting instructions.
    steps: String,
}

fn order_of(src: &str) -> Found {
    datum_occt::measure_stacks();
    let compiled = datum_core::pipeline::compile(src);
    assert!(compiled.accepted(), "{:?}\n{src}", compiled.diagnostics);
    let d = datum_core::mechanism::check_view(&compiled.design.expect("design"));
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let search = OrderSearch::Pruned;
    let order = solve_order_with_search(&d, &graph, &solved, &mut OcctBackend::new(), &[], search);
    let names = member_display_names(&d, &graph);
    let there = order.in_place.map(|p| &order.order[p.members..]);
    Found {
        steps: datum_core::mounting::instructions(&d, &graph, &solved, &order).render(),
        says: says(&order),
        there: there.map(|all| all.iter().map(|&m| names[m].clone()).collect()),
        first: order
            .there_first
            .iter()
            .map(|&m| names[m].clone())
            .collect(),
        detail: order.detail,
    }
}

fn assert_goes(what: &str, src: &str, goes: &Goes) {
    let found = order_of(src);
    let told = format!("{what}: {}\n{src}", found.detail);
    let there = match goes {
        NotWith(part) => {
            assert_eq!(found.says, Says::NotFound, "{told}");
            let who = format!("no way found for `{part}`");
            assert!(found.detail.contains(&who), "{told}");
            return;
        }
        Then(parts) => Some(parts.iter().map(|p| p.to_string()).collect()),
        AsOne => None,
    };
    assert_eq!(found.says, Says::Ordered, "{told}");
    assert_eq!(found.there, there, "{told}");
}

fn machine(lines: &str) -> String {
    format!(
        "struct Seat {{ d: Length }}
struct Panel {{ d: Length, t: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
{lines}}}
"
    )
}

/// Parts `a` and `b` joined by `kind` in a frame at `at` that looks along `+Z`, or is turned by `turn`.
fn joined(kind: &str, [a, b]: [&str; 2], at: &str, turn: &str) -> String {
    let marker = match turn {
        "" => format!("move(m, {at})"),
        turn => format!("move(rotate(m, {turn}), {at})"),
    };
    let i = format!("{a}_{b}_{kind}");
    format!(
        "    let {i} = {marker};
    {kind}(provide({a}.{i}, Seat {{ d: 1mm }}, {i}), provide({b}.{i}, Seat {{ d: 1mm }}, {i}));\n"
    )
}

/// Along `+X`, and along `+Y`.
const X: &str = "0, 1, 0, 90deg";
const Y: &str = "1, 0, 0, -90deg";

const SLAB: &str = "move(box(100mm, 100mm, 10mm), -35mm, -35mm, -10mm)";
/// The slab as the lid of a closed box.
const CLOSED: &str =
    "cut(move(box(100mm, 100mm, 60mm), -35mm, -35mm, -60mm), move(box(80mm, 80mm, 40mm), -25mm, -25mm, -50mm))";

/// The slab as the floor of a case with a roof; `deep` 200 mm it is open at one side, 120 mm it is not.
fn in_a_case(deep: &str) -> String {
    format!("cut(move(box(140mm, 140mm, 130mm), -55mm, -55mm, -10mm), move(box(120mm, {deep}, 110mm), -45mm, -45mm, 0mm))")
}

/// A foot on the `table`, glued to a plate under it through a hole of that.
fn plate_below(table: &str) -> String {
    machine(&format!(
        "    let foot = box(30mm, 30mm, 14mm);
    let table = reference(cut({table}, move(cylinder(12.4mm, 20mm, z), 15mm, 15mm, -15mm)));
    let neck = move(cylinder(12mm, 10mm, z), 15mm, 15mm, -10mm);
    let plate = fuse(neck, move(cylinder(40mm, 4mm, z), 15mm, 15mm, -14mm));
{}{}{}    place(table);
    emit assembly(foot, plate, table);
",
        joined("attach", ["foot", "table"], "5mm, 5mm, 0mm", ""),
        joined("glue", ["table", "plate"], "28mm, 15mm, -10mm", ""),
        joined("glue", ["foot", "plate"], "15mm, 15mm, 0mm", ""),
    ))
}

/// [`plate_below`] with 6 mm of room round the neck.
fn in_a_wide_hole(src: &str) -> String {
    let edits = [
        ("cylinder(12.4mm, 20mm", "cylinder(24mm, 20mm"),
        ("28mm, 15mm, -10mm", "31mm, 15mm, -10mm"),
    ];
    edits.iter().fold(src.to_string(), |src, (from, to)| {
        assert_eq!(src.matches(from).count(), 1, "{src}");
        src.replace(from, to)
    })
}

/// A foot and a tall leg beside it, both on the `table`.
fn leg_on(table: &str) -> String {
    machine(&format!(
        "    let foot = box(30mm, 30mm, 14mm);
    let leg = move(box(10mm, 30mm, 60mm), 30mm, 0mm, 0mm);
    let table = reference({table});
{}{}{}    place(table);
    emit assembly(foot, leg, table);
",
        joined("attach", ["foot", "table"], "5mm, 5mm, 0mm", ""),
        joined("attach", ["leg", "table"], "35mm, 5mm, 0mm", ""),
        joined("glue", ["foot", "leg"], "30mm, 15mm, 7mm", X),
    ))
}

/// A foot and a hood over it, 100 mm wide and 90 mm high, both on the `table`.
fn hood_that_fills(table: &str) -> String {
    machine(&format!(
        "    let foot = box(30mm, 30mm, 14mm);
    let table = reference({table});
    let shell = cut(move(box(100mm, 100mm, 90mm), -35mm, -35mm, 0mm), move(box(90mm, 90mm, 76mm), -30mm, -30mm, -1mm));
    let hood = fuse(shell, move(box(10mm, 10mm, 62mm), 10mm, 10mm, 14mm));
{}{}{}    place(table);
    emit assembly(foot, hood, table);
",
        joined("attach", ["foot", "table"], "5mm, 5mm, 0mm", ""),
        joined("attach", ["hood", "table"], "-34mm, -34mm, 0mm", ""),
        joined("glue", ["foot", "hood"], "15mm, 15mm, 14mm", ""),
    ))
}

/// The machine of #460: a disc under the table, its neck in a hole of that, and a printed screw through both into
/// the foot. `disc`: nothing, or the word that it is bought.
fn screwed_from_below(table: &str, disc: &str) -> String {
    machine(&format!(
        "    let tap = move(printed_thread_hole(6mm, 1mm, 9mm), 15mm, 15mm, 0mm);
    let foot = cut(box(30mm, 30mm, 14mm), tap);
    let slot = move(cylinder(12.4mm, 6mm, z), 15mm, 15mm, -5mm);
    let table = reference(cut({table}, slot));
    let neck = move(cylinder(12mm, 3.6mm, z), 15mm, 15mm, -4mm);
    let flange = move(cylinder(24mm, 3mm, z), 15mm, 15mm, -7mm);
    let disc = {disc}(cut(fuse(neck, flange), move(cylinder(6.6mm, 9mm, z), 15mm, 15mm, -8mm)));
    let thread = printed_thread(6mm, 1mm, 8mm);
    let shank = move(cylinder(5.2mm, 7.1mm, z), 0mm, 0mm, -7mm);
    let s = fuse(thread, shank, move(cylinder(11mm, 6mm, z), 0mm, 0mm, -13mm));
    screw(tap, thread);
    let at = move(rotate(m, 1, 0, 0, 180deg), 15mm, 15mm, -4mm);
    panel_mount(provide(table.slot, Panel {{ d: 12mm, t: 4mm }}, at), provide(disc.neck, Panel {{ d: 12mm, t: 4mm }}, at));
{}    place(table);
    emit assembly(foot, disc, s, table);
",
        joined("glue", ["table", "foot"], "25mm, 25mm, 0mm", ""),
    ))
}

/// `src`, and the same with `from` in the list of its parts written as `to`; each beside a spring, too.
fn four_of(src: &str, [from, to]: [&str; 2]) -> [String; 4] {
    assert_eq!(src.matches(from).count(), 1, "{src}");
    let turned = src.replace(from, to);
    let first = |s: &str| match s.contains("assembly(plate, ") {
        true => "plate",
        false => "foot",
    };
    let springs = [src, &turned[..]].map(|s| beside_a_spring(s, first(s)));
    let [one, other] = springs;
    [src.to_string(), turned, one, other]
}

/// A foot over the `table` and a plate 30 mm square, or `wide`, under it, with a boss up to the foot, and one bolt
/// in the middle of both. Only the foot is joined to the table, by `on`, or where it lies on that.
fn held_by_one_bolt(table: &str, wide: u32, on: Option<String>) -> String {
    let on = on.unwrap_or_else(|| joined("attach", ["foot", "table"], "28mm, 28mm, 0mm", ""));
    let at = 15.0 - f64::from(wide) / 2.0;
    machine(&format!(
        "    let hole = move(cylinder(3.4mm, 30mm, z), 15mm, 15mm, -20mm);
    let foot = cut(box(30mm, 30mm, 14mm), move(cylinder(2.5mm, 9mm, z), 15mm, 15mm, -0.5mm));
    let table = reference({table});
    let boss = move(cylinder(14mm, 5mm, z), 15mm, 15mm, -5mm);
    let plate = cut(fuse(move(box({wide}mm, {wide}mm, 4mm), {at}mm, {at}mm, -8mm), boss), hole);
    let a = move(rotate(m, 1, 0, 0, 180deg), 15mm, 15mm, 0mm);
    bolt(provide(foot.a, Seat {{ d: 1mm }}, a), provide(plate.a, Seat {{ d: 1mm }}, a), cap_screw(M3, 16));
{}{on}    place(table);
    emit assembly(foot, plate, table);
",
        joined("glue", ["foot", "plate"], "20mm, 15mm, 0mm", ""),
    ))
}

/// A foot on the `table` and a plate under it, held to each other by two bolts, and by nothing to the table.
fn clamped(table: &str) -> String {
    machine(&format!(
        "    let holes = fuse(move(cylinder(3.4mm, 30mm, z), 8mm, 15mm, -20mm), move(cylinder(3.4mm, 30mm, z), 22mm, 15mm, -20mm));
    let taps = fuse(move(cylinder(2.5mm, 9mm, z), 8mm, 15mm, -0.5mm), move(cylinder(2.5mm, 9mm, z), 22mm, 15mm, -0.5mm));
    let foot = cut(box(30mm, 30mm, 14mm), taps);
    let table = reference({table});
    let plate = cut(move(box(30mm, 30mm, 4mm), 0mm, 0mm, -8mm), holes);
    let a = move(rotate(m, 1, 0, 0, 180deg), 8mm, 15mm, 0mm);
    let b = move(rotate(m, 1, 0, 0, 180deg), 22mm, 15mm, 0mm);
    bolt(provide(foot.a, Seat {{ d: 1mm }}, a), provide(plate.a, Seat {{ d: 1mm }}, a), cap_screw(M3, 16));
    bolt(provide(foot.b, Seat {{ d: 1mm }}, b), provide(plate.b, Seat {{ d: 1mm }}, b), cap_screw(M3, 16));
{}    place(table);
    emit assembly(foot, plate, table);
",
        joined("attach", ["foot", "table"], "28mm, 28mm, 0mm", ""),
    ))
}

/// Two halves of a clamp, bolted to each other round a `post`. `rear` is joined to that, too, if it `holds`.
fn clamp(head: &str, holds: bool) -> String {
    let rear = joined("attach", ["rear", "post"], "0mm, 10mm, 50mm", Y);
    machine(&format!(
        "    let along = rotate(cylinder(1mm, 1mm, z), 1, 0, 0, -90deg);
    let bore = move(cylinder(20.4mm, 30mm, z), 0mm, 0mm, 35mm);
    let ears = move(box(80mm, 12mm, 20mm), -40mm, -6mm, 40mm);
    let whole = cut(fuse(move(cylinder(50mm, 20mm, z), 0mm, 0mm, 40mm), ears), bore);
    let hole = rotate(cylinder(3.4mm, 40mm, z), 1, 0, 0, 90deg);
    let tap = rotate(cylinder(2.5mm, 5.8mm, z), 1, 0, 0, 90deg);
    let taps = fuse(move(tap, 33mm, 0.2mm, 50mm), move(tap, -33mm, 0.2mm, 50mm));
    let holes = fuse(move(hole, 33mm, 20mm, 50mm), move(hole, -33mm, 20mm, 50mm));
    let front = cut(whole, fuse(move(box(100mm, 60mm, 40mm), -50mm, 0mm, 30mm), taps));
    let rear = cut(whole, fuse(move(box(100mm, 60mm, 40mm), -50mm, -60mm, 30mm), holes));
    let post = reference(fuse(cylinder(20mm, 120mm, z), move(cylinder(90mm, 5mm, z), 0mm, 0mm, -5mm){head}));
    let a = move(along, 33mm, 0mm, 50mm);
    let b = move(along, -33mm, 0mm, 50mm);
    bolt(provide(front.a, Seat {{ d: 1mm }}, a), provide(rear.a, Seat {{ d: 1mm }}, a), cap_screw(M3, 10));
    bolt(provide(front.b, Seat {{ d: 1mm }}, b), provide(rear.b, Seat {{ d: 1mm }}, b), cap_screw(M3, 10));
{}{}    place(post);
    emit assembly(front, rear, post);
",
        joined("attach", ["front", "post"], "0mm, -10mm, 50mm", Y),
        if holds { &rear } else { "" },
    ))
}

const HEAD: &str = ", move(cylinder(40mm, 10mm, z), 0mm, 0mm, 110mm)";

/// A plate with two keyholes, on two pins of the wall with heads: 14 mm up, then off. A box is glued to it.
fn on_hooks(members: &str) -> String {
    machine(&format!(
        "    let lying = rotate(cylinder(1mm, 1mm, z), 1, 0, 0, 90deg);
    let pin = fuse(rotate(cylinder(5mm, 12mm, z), 1, 0, 0, 90deg), move(rotate(cylinder(10mm, 3mm, z), 1, 0, 0, 90deg), 0mm, -8mm, 0mm));
    let wall = reference(fuse(move(box(200mm, 6mm, 160mm), -100mm, 0mm, -40mm), move(pin, -20mm, 0mm, 40mm), move(pin, 20mm, 0mm, 40mm)));
    let round = rotate(cylinder(5.6mm, 6mm, z), 1, 0, 0, 90deg);
    let wide = rotate(cylinder(11mm, 6mm, z), 1, 0, 0, 90deg);
    let keyhole = fuse(move(wide, 0mm, 1mm, 26mm), move(box(5.6mm, 6mm, 14mm), -2.8mm, -5mm, 26mm), move(round, 0mm, 1mm, 40mm));
    let hung = cut(move(box(70mm, 4mm, 50mm), -35mm, -4mm, 10mm), fuse(move(keyhole, -20mm, 0mm, 0mm), move(keyhole, 20mm, 0mm, 0mm)));
    let case = cut(move(box(70mm, 40mm, 50mm), -35mm, -44mm, 10mm), move(box(60mm, 20mm, 40mm), -30mm, -20mm, 15mm));
{}{}    place(wall);
    emit assembly({members}, wall);
",
        joined("glue", ["case", "hung"], "-33mm, -4mm, 12mm", Y),
        joined("attach", ["hung", "wall"], "-33mm, 0mm, 50mm", Y),
    ))
}

/// A foot in a pocket of the table, which it only leaves upward, and a hood over it with a runner in an undercut
/// groove, which it only leaves along X.
fn hood_in_a_groove(more: &str) -> String {
    machine(&format!(
        "    let foot = move(box(30mm, 30mm, 20mm), 0mm, 0mm, -3mm);
    let pocket = move(box(30.4mm, 30.4mm, 5mm), -0.2mm, -0.2mm, -3mm);
    let groove = fuse(move(box(200mm, 6.4mm, 5mm), -20mm, 40mm, -4mm), move(box(200mm, 12.4mm, 3.4mm), -20mm, 37mm, -7mm));
    let slab = cut(move(box(130mm, 100mm, 20mm), -50mm, -30mm, -20mm), fuse(pocket, groove));
    let table = reference({more});
    let runner = fuse(move(box(30mm, 6mm, 7mm), 0mm, 40.2mm, -4mm), move(box(30mm, 12mm, 3mm), 0mm, 37.2mm, -6.8mm));
    let hood = fuse(runner, move(box(30mm, 6mm, 20mm), 0mm, 40.2mm, 0mm), move(box(30mm, 46mm, 4mm), 0mm, 0mm, 17mm));
{}{}{}    place(table);
    emit assembly(foot, hood, table);
",
        joined("rest", ["foot", "hood"], "5mm, 5mm, 17mm", ""),
        joined("attach", ["hood", "table"], "15mm, 43.2mm, -6.8mm", X),
        joined("attach", ["foot", "table"], "15mm, 15mm, -3mm", ""),
    ))
}

/// `src` with a second place, a floor `gap` under the table's plane.
fn over_a_floor(src: &str, gap: &str) -> String {
    let floor = format!(
        "    let floor = reference(move(box(140mm, 140mm, 10mm), -55mm, -55mm, {gap} - 10mm));
{}    place(floor);
    place(table);",
        joined(
            "attach",
            ["table", "floor"],
            &format!("-30mm, -30mm, {gap}"),
            ""
        )
    );
    src.replace("    place(table);", &floor)
        .replace("table);\n}", "table, floor);\n}")
}

// Value: protects=what a connector joins to the place comes along when the machine is lifted, pushed or unhooked out of
// it, and the machine is put together outside as before: a leg beside the foot, under a roof and in a closed room, a hood
// that fills that, so that it does not move far in there, a
// bracket that hangs on two hooks (up, then off), whichever of the two is the ground part, a clamp on a plain post,
// parts bolted together through a slot that is open at the table's edge; fails_when=only straight ways are asked (the
// bracket stays behind and nothing goes in), or a room without a way out leaves everything behind; why_new=nothing was
// asked of these parts (#460); seam=none
#[test]
fn what_comes_along_is_put_together_outside() {
    let slot = "cut(move(box(100mm, 100mm, 4mm), -35mm, -35mm, -4mm), move(box(24mm, 60mm, 10mm), 3mm, 13mm, -7mm))";
    for (what, src) in [
        ("a leg on a table", leg_on(SLAB)),
        ("in a case open at one side", leg_on(&in_a_case("200mm"))),
        ("in a closed room", leg_on(&in_a_case("120mm"))),
        (
            "in a room that it fills",
            hood_that_fills(&in_a_case("120mm")),
        ),
        ("a bracket on hooks", on_hooks("case, hung")),
        ("a bracket on hooks, the ground", on_hooks("hung, case")),
        ("a clamp on a plain post", clamp("", true)),
        ("a slot open at the edge", clamped(slot)),
    ] {
        assert_goes(what, &src, &AsOne);
    }
}

// Value: protects=a part that is joined to the place, or bolted through it, on the far side goes in when the machine
// stands there, with what goes in after it, and not at all where that side is closed: #460 with a disc that is made
// and one that is bought, a plate glued on from below or held by two bolts through the table alone, the second half of
// a clamp on a post with a head, a hood in an undercut groove, a plate under a closed case; fails_when=it is put
// together outside (ORDERED with no step for the place, all of them), or, in a wide hole of the case, it is taken to
// come along because it moves a bit; why_new=#460; seam=none
#[test]
fn what_is_on_the_far_side_goes_in_when_the_machine_stands_there() {
    let (thin, box_460) = (
        "move(box(100mm, 100mm, 4mm), -35mm, -35mm, -4mm)",
        "cut(move(box(100mm, 100mm, 64mm), -35mm, -35mm, -64mm), move(box(80mm, 80mm, 50mm), -25mm, -25mm, -54mm))",
    );
    let shut = "fuse(slab, move(box(6mm, 100mm, 40mm), 76mm, -30mm, -20mm), move(box(6mm, 100mm, 40mm), -52mm, -30mm, -20mm))";
    let with_holes = |table: &str| clamped(&format!("cut({table}, holes)"));
    for (what, open, there, closed, stays) in [
        (
            "a disc and a screw",
            screwed_from_below(thin, ""),
            &["disc", "s"][..],
            Some(screwed_from_below(box_460, "")),
            "disc",
        ),
        (
            "a bought disc",
            screwed_from_below(thin, "reference"),
            &["disc", "s"],
            Some(screwed_from_below(box_460, "reference")),
            "disc",
        ),
        (
            "a plate glued on",
            plate_below(SLAB),
            &["plate"],
            Some(plate_below(CLOSED)),
            "plate",
        ),
        (
            "a plate bolted on",
            with_holes(thin),
            &["plate"],
            Some(with_holes(box_460)),
            "plate",
        ),
        ("half a clamp", clamp(HEAD, true), &["rear"], None, ""),
        (
            "a hood in a groove",
            hood_in_a_groove("slab"),
            &["hood"],
            Some(hood_in_a_groove(shut)),
            "hood",
        ),
        // (The roof is over the table: under that there is room.)
        (
            "under a case",
            plate_below(&in_a_case("120mm")),
            &["plate"],
            None,
            "",
        ),
        (
            "under a case, in a wide hole",
            in_a_wide_hole(&plate_below(&in_a_case("120mm"))),
            &["plate"],
            None,
            "",
        ),
    ] {
        assert_goes(what, &open, &Then(there));
        if let Some(closed) = closed {
            assert_goes(&format!("{what}, closed"), &closed, &NotWith(stays));
        }
    }
}

// Value: protects=a bolt goes through the place where that is closed round it at any distance: through a hole 24 mm
// wide, round or square, under a foot and over a plate of 30 mm, the plate goes in when the machine stands there, and
// not at all in a closed box; whichever of the two is the ground part; a hole that is open at the table's edge, a plate
// that fits through it, and the walls of a tray round the whole machine, keep nothing in; fails_when=the rim is looked
// for no farther away than the bolt is wide (ORDERED on the bench, though the joined plates do not go over the table),
// or walls all round are taken for a hole (a machine in a tray is refused, or gets a step in it); why_new=the hole was
// as narrow as the bolt; seam=none
#[test]
fn a_bolt_in_a_wide_hole_goes_through_the_place() {
    let thin = "move(box(100mm, 100mm, 4mm), -35mm, -35mm, -4mm)";
    let shut = "cut(move(box(100mm, 100mm, 64mm), -35mm, -35mm, -64mm), move(box(80mm, 80mm, 50mm), -25mm, -25mm, -54mm))";
    let round =
        |table: &str| format!("cut({table}, move(cylinder(24mm, 6mm, z), 15mm, 15mm, -5mm))");
    let square = format!("cut({thin}, move(box(26mm, 26mm, 6mm), 2mm, 2mm, -5mm))");
    let open = format!("cut({thin}, move(box(24mm, 80mm, 6mm), 3mm, 3mm, -5mm))");
    let turned = ["(foot, plate, table)", "(plate, foot, table)"];
    for (what, table) in [("a round hole", round(thin)), ("a square one", square)] {
        let [foot, plate, foot_spring, plate_spring] =
            four_of(&held_by_one_bolt(&table, 30, None), turned);
        for src in [foot, foot_spring] {
            assert_goes(what, &src, &Then(&["plate"]));
        }
        for src in [plate, plate_spring] {
            assert_goes(what, &src, &Then(&["foot"]));
        }
    }
    for src in four_of(&held_by_one_bolt(&round(shut), 30, None), turned) {
        let found = order_of(&src);
        assert_ne!(found.says, Says::Ordered, "{}\n{src}", found.detail);
    }
    let tray = "fuse(cut(move(box(100mm, 100mm, 40mm), -35mm, -35mm, -18mm), move(box(90mm, 90mm, 40mm), -30mm, -30mm, -13mm)), move(box(10mm, 10mm, 27mm), 30mm, 10mm, -13mm))";
    let beside = joined("attach", ["foot", "table"], "30mm, 15mm, 5mm", X);
    for (what, src) in [
        ("open at the edge", held_by_one_bolt(&open, 30, None)),
        (
            "a plate that fits through",
            held_by_one_bolt(&round(thin), 16, None),
        ),
        ("a tray", held_by_one_bolt(tray, 30, Some(beside))),
    ] {
        let listed = ["(foot, plate, table)", "(foot, table, plate)"];
        for src in four_of(&src, listed) {
            assert_goes(what, &src, &AsOne);
        }
    }
}

/// A foot on a table, held by two printed screws from below through discs under that. A ledge is under the rim of the
/// second disc: that one goes 4 mm down, and then aside, once its screw is out.
fn on_two_screws() -> String {
    machine(&format!(
        "    let tap_a = move(printed_thread_hole(6mm, 1mm, 9mm), 15mm, 15mm, 0mm);
    let tap_b = move(printed_thread_hole(6mm, 1mm, 9mm), 55mm, 15mm, 0mm);
    let foot = cut(box(70mm, 30mm, 14mm), fuse(tap_a, tap_b));
    let slot = move(cylinder(12.4mm, 6mm, z), 15mm, 15mm, -5mm);
    let slab = move(box(140mm, 100mm, 4mm), -35mm, -35mm, -4mm);
    let ledge = fuse(move(box(4mm, 30mm, 16mm), 68mm, 0mm, -20mm), move(box(10mm, 30mm, 8.5mm), 62mm, 0mm, -20mm));
    let table = reference(fuse(cut(slab, fuse(slot, move(slot, 40mm, 0mm, 0mm))), ledge));
    let round = fuse(move(cylinder(12mm, 3.6mm, z), 0mm, 0mm, -4mm), move(cylinder(24mm, 3mm, z), 0mm, 0mm, -7mm));
    let disc = cut(round, move(cylinder(6.6mm, 9mm, z), 0mm, 0mm, -8mm));
    let disc_a = move(disc, 15mm, 15mm, 0mm);
    let disc_b = move(disc, 55mm, 15mm, 0mm);
    let head = fuse(move(cylinder(5.2mm, 7.1mm, z), 0mm, 0mm, -7mm), move(cylinder(11mm, 6mm, z), 0mm, 0mm, -13mm));
    let thread_a = printed_thread(6mm, 1mm, 8mm);
    let thread_b = printed_thread(6mm, 1mm, 8mm);
    let screw_a = fuse(thread_a, head);
    let screw_b = fuse(thread_b, head);
    screw(tap_a, thread_a);
    screw(tap_b, thread_b);
    let neck = Panel {{ d: 12mm, t: 4mm }};
    let at_a = move(rotate(m, 1, 0, 0, 180deg), 15mm, 15mm, -4mm);
    let at_b = move(rotate(m, 1, 0, 0, 180deg), 55mm, 15mm, -4mm);
    panel_mount(provide(table.a, neck, at_a), provide(disc_a.neck, neck, at_a));
    panel_mount(provide(table.b, neck, at_b), provide(disc_b.neck, neck, at_b));
{}    place(table);
    emit assembly(foot, disc_a, disc_b, screw_a, screw_b, table);
",
        joined("attach", ["foot", "table"], "35mm, 25mm, 0mm", ""),
    ))
}

// Value: protects=a printed screw from below goes in when the machine stands there, also where it holds nothing but the
// foot on the table, and each one after its own disc, which it goes through; fails_when=only what a connector joins to
// the place is asked: a screw is joined to the foot alone, and is put in outside, its head under a table that is not
// there yet; why_new=a machine got steps with a screw held in the air, and no test saw it; seam=none
#[test]
fn a_screw_from_below_goes_in_after_the_disc_it_holds() {
    let there = Then(&["disc_b", "screw_b", "disc_a", "screw_a"]);
    assert_goes("two discs", &on_two_screws(), &there);
    let alone = machine(&format!(
        "    let tap = move(printed_thread_hole(6mm, 1mm, 9mm), 15mm, 15mm, 0mm);
    let foot = cut(box(30mm, 30mm, 14mm), tap);
    let hole = move(cylinder(6.6mm, 6mm, z), 15mm, 15mm, -5mm);
    let table = reference(cut(move(box(100mm, 100mm, 4mm), -35mm, -35mm, -4mm), hole));
    let thread = printed_thread(6mm, 1mm, 8mm);
    let shank = move(cylinder(5.2mm, 7.1mm, z), 0mm, 0mm, -7mm);
    let s = fuse(thread, shank, move(cylinder(11mm, 6mm, z), 0mm, 0mm, -10mm));
    screw(tap, thread);
{}    place(table);
    emit assembly(foot, s, table);
",
        joined("attach", ["foot", "table"], "25mm, 25mm, 0mm", ""),
    ));
    assert_goes("a screw alone", &alone, &Then(&["s"]));
}

/// `src` with a second place, a floor `gap` under the table's plane that is joined to the foot alone.
fn over_a_loose_floor(src: &str, gap: &str) -> String {
    let joint = joined(
        "attach",
        ["foot", "floor"],
        &format!("-52mm, -52mm, {gap}"),
        "",
    );
    let floor = format!(
        "    let floor = reference(move(box(140mm, 140mm, 10mm), -55mm, -55mm, {gap} - 10mm));
{joint}    place(floor);
    place(table);"
    );
    src.replace("    place(table);", &floor)
        .replace("table);\n}", "table, floor);\n}")
}

// Value: protects=a place that only the ground part is joined to, and that nothing goes into, comes last where the
// machine cannot be put together over it: the plate and the screw from under the table go in while the floor, too
// near for them, is not there yet, and then all of it is set onto that, in this order; with room over the floor all
// of the place is there at once, and in a closed table no order of the places helps; fails_when=the floor keeps the
// plate out (no way found: a machine on a plate on a field, which somebody has built), or nothing says that it comes
// last; why_new=all places were there at once; seam=none
#[test]
fn a_place_that_nothing_goes_into_comes_last() {
    let last = "the machine is set into `floor` last, with all the rest";
    let near = over_a_loose_floor(&plate_below(SLAB), "-16mm");
    assert_goes("a loose floor 16 mm down", &near, &Then(&["plate"]));
    assert!(order_of(&near).detail.ends_with(last));
    let closed = over_a_loose_floor(&plate_below(CLOSED), "-80mm");
    assert_goes("a closed table", &closed, &NotWith("plate"));

    let src = include_str!("../../datum-cli/tests/fixtures/mounting/from_under_the_table.datum");
    let found = order_of(src);
    assert!(found.detail.ends_with(last), "{}", found.detail);
    let at = |what: &str| {
        let at = found.steps.find(what);
        at.unwrap_or_else(|| panic!("no {what:?}: {}", found.steps))
    };
    let steps = [
        "Place `foot`",
        "Set the machine, as it is now, into its place in `table`, where",
        "Put `disc` in place in `table`, moving up (+Z), and hold it there until something else holds it.",
        "Screw `s`",
        "Set the machine, with all that it stands in, into its place in `floor`",
    ];
    assert!(steps.map(at).is_sorted(), "{}", found.steps);
    // (And where nothing is on the far side, all of it is one place, as before.)
    let leg = over_a_loose_floor(&leg_on(SLAB), "-16mm");
    assert_goes("a leg over a loose floor", &leg, &AsOne);
    assert!(!order_of(&leg).detail.contains("last"));
}

// Value: protects=which of two loose places comes last is asked of each: a table that bolts go through is there first,
// and the floor 13 mm under it, or a tray there with a rim round everything, or a room with a roof, comes last, though
// both of them are joined to nothing but the foot; fails_when=none comes last because all are loose (the floor keeps the
// bolts out: a clamp that anybody bolts together at the table and sets down with it is refused), or the walls round the
// bolts are taken for a hole; why_new=one table had a part joined to it; seam=none
#[test]
fn each_of_two_loose_places_is_asked_whether_it_comes_last() {
    let thin = "cut(move(box(100mm, 100mm, 4mm), -35mm, -35mm, -4mm), holes)";
    let floor = over_a_loose_floor(&clamped(thin), "-13mm");
    let flat = "move(box(140mm, 140mm, 10mm), -55mm, -55mm, -13mm - 10mm)";
    let rim = "cut(move(box(140mm, 140mm, 30mm), -55mm, -55mm, -23mm), move(box(130mm, 130mm, 20mm), -50mm, -50mm, -13mm))";
    assert_eq!(floor.matches(flat).count(), 1, "{floor}");
    let room = "cut(move(box(140mm, 140mm, 200mm), -55mm, -55mm, -23mm), move(box(130mm, 130mm, 180mm), -50mm, -50mm, -13mm))";
    let round = |walls: &str| {
        let src = floor.replace(flat, walls);
        src.replace("-52mm, -52mm", "-48mm, -48mm")
    };
    let (tray, room) = (round(rim), round(room));
    for (what, src) in [("a floor", &floor), ("a tray", &tray), ("a room", &room)] {
        for src in four_of(src, ["plate, table, floor)", "floor, table, plate)"]) {
            let found = order_of(&src);
            assert_eq!(found.says, Says::Ordered, "{what}: {}\n{src}", found.detail);
            assert_eq!(
                found.there,
                Some(vec!["plate".to_string()]),
                "{what}\n{src}"
            );
            let last = "the machine is set into `floor` last, with all the rest";
            assert!(found.detail.ends_with(last), "{what}: {}", found.detail);
        }
    }
}

// Value: protects=a place that bolts go through does not come last, though only the ground part is joined to it: the
// plate that they hold goes in behind the wall when the machine stands before that; fails_when=the machine gets that
// plate outside and is set into the wall with it (a false pass); why_new=what a bolt goes through was no joint of the
// place; seam=none
#[test]
fn a_place_that_bolts_go_through_does_not_come_last() {
    let src = plate_below(SLAB)
        .replace(
            "    let foot = box(30mm, 30mm, 14mm);",
            "    let bore = rotate(cylinder(3.4mm, 40mm, z), 1, 0, 0, -90deg);
    let tap = rotate(cylinder(2.5mm, 9mm, z), 1, 0, 0, -90deg);
    let holes = fuse(move(bore, 8mm, 25mm, 7mm), move(bore, 22mm, 25mm, 7mm));
    let taps = fuse(move(tap, 8mm, 21.5mm, 7mm), move(tap, 22mm, 21.5mm, 7mm));
    let foot = cut(box(30mm, 30mm, 14mm), taps);
    let wall = reference(cut(move(box(100mm, 10mm, 80mm), -35mm, 30mm, 0mm), holes));
    let back = cut(move(box(30mm, 4mm, 14mm), 0mm, 40mm, 0mm), holes);
    let a = move(rotate(m, 1, 0, 0, -90deg), 8mm, 30mm, 7mm);
    let b = move(rotate(m, 1, 0, 0, -90deg), 22mm, 30mm, 7mm);
    bolt(provide(foot.a, Seat { d: 1mm }, a), provide(back.a, Seat { d: 1mm }, a), cap_screw(M3, 20));
    bolt(provide(foot.b, Seat { d: 1mm }, b), provide(back.b, Seat { d: 1mm }, b), cap_screw(M3, 20));",
        )
        .replace(
            "    place(table);",
            &(joined("attach", ["foot", "wall"], "15mm, 30mm, 11mm", Y)
                + "    place(wall);\n    place(table);"),
        )
        .replace("plate, table);\n}", "plate, back, table, wall);\n}");
    assert_goes(
        "a wall with bolts through it",
        &src,
        &Then(&["plate", "back"]),
    );
}

// Value: protects=several places are there at once: a floor with room under the table changes nothing, one so near that
// the plate does not come out over it leaves its way in open, and the message says why; a wall beside the machine keeps
// nothing in; fails_when=only the place that the part is joined to is in its way (ORDERED over the near floor);
// why_new=no part had two places round it; seam=none
#[test]
fn several_places_are_there_at_once() {
    let far = over_a_floor(&plate_below(SLAB), "-60mm");
    assert_goes("a floor 60 mm down", &far, &Then(&["plate"]));
    // (The plate is 14 mm high, and there are 6 mm under the table.)
    let near = over_a_floor(&plate_below(SLAB), "-16mm");
    assert_goes("a floor 16 mm down", &near, &NotWith("plate"));
    let beside = leg_on(SLAB).replace(
        "    place(table);",
        &format!(
            "    let wall = reference(move(box(100mm, 5mm, 80mm), -35mm, 30mm, 0mm));
{}    place(wall);
    place(table);",
            joined("attach", ["leg", "wall"], "35mm, 30mm, 10mm", Y)
        ),
    );
    let beside = beside.replace("table);\n}", "table, wall);\n}");
    assert_goes("a wall beside it", &beside, &AsOne);
}

// Value: protects=the ways into the place are tried by how much they leave behind, all of them: with a second part on a
// pin beside the foot the way onto the wall's pin leaves two, and is the only one that works, for the one that leaves
// only `side` does not let that in; fails_when=only the ways that leave the fewest are tried (no way found for `side`);
// why_new=both ways left one part; seam=none
#[test]
fn a_way_that_leaves_more_behind_is_tried_too() {
    let more = "    let pin_2 = move(cylinder(8mm, 12mm, z), 15mm, -15mm, 0mm);
    let up_2 = cut(move(block, 0mm, -30mm, 0mm), move(cylinder(8.4mm, 16mm, z), 15mm, -15mm, -1mm));
    let lying = "
        .to_string();
    let mates = joined("attach", ["up_2", "table"], "5mm, -25mm, 0mm", "")
        + &joined("glue", ["foot", "up_2"], "15mm, 0mm, 7mm", "1, 0, 0, 90deg")
        + "    place(table);";
    let mut src = on_two_pins(false, true);
    for (from, to) in [
        ("    let lying = ", &more[..]),
        (", pin, lying, ", ", pin, pin_2, lying, "),
        ("    place(table);", &mates),
        ("(foot, up, side, table)", "(foot, up, up_2, side, table)"),
    ] {
        assert_eq!(src.matches(from).count(), 1, "{from}: {src}");
        src = src.replace(from, to);
    }
    for src in four_of(&src, ["up, up_2, side, table)", "side, up_2, up, table)"]) {
        let found = order_of(&src);
        assert_eq!(found.says, Says::Ordered, "{}", found.detail);
        let mut there = found.there.unwrap_or_default();
        there.sort();
        assert_eq!(there, ["up", "up_2"], "{}", found.detail);
    }
}

/// A foot with two others glued to it: `up` is on a pin of the table, `side` on one of the wall that looks along X.
/// The first pin is beside the foot, or, `ahead`, where the foot would pass if all of it came along X. `lip`: `side`
/// reaches over the foot.
fn on_two_pins(ahead: bool, lip: bool) -> String {
    let lip = match lip {
        true => ", move(box(10mm, 10mm, 13mm), -10mm, 0mm, 5mm), move(box(20mm, 10mm, 4mm), -10mm, 0mm, 14mm)",
        false => "",
    };
    let ([x, y], turn) = match ahead {
        true => (["30mm", "0mm"], X),
        false => (["0mm", "30mm"], Y),
    };
    let at = if ahead {
        "30mm, 15mm, 7mm"
    } else {
        "15mm, 30mm, 7mm"
    };
    machine(&format!(
        "    let foot = box(30mm, 30mm, 14mm);
    let block = box(30mm, 30mm, 14mm);
    let pin = move(cylinder(8mm, 12mm, z), 15mm + {x}, 15mm + {y}, 0mm);
    let up = cut(move(block, {x}, {y}, 0mm), move(cylinder(8.4mm, 16mm, z), 15mm + {x}, 15mm + {y}, -1mm));
    let lying = move(rotate(cylinder(8mm, 14mm, z), 0, 1, 0, 90deg), -24mm, 15mm, 8mm);
    let bore = move(rotate(cylinder(8.4mm, 20mm, z), 0, 1, 0, 90deg), -28mm, 15mm, 8mm);
    let ear = cut(move(box(14mm, 30mm, 16mm), -24mm, 0mm, 0mm), bore);
    let side = fuse(ear, move(box(10mm, 10mm, 5mm), -10mm, 0mm, 0mm){lip});
    let table = reference(fuse({SLAB}, pin, lying, move(box(6mm, 100mm, 60mm), -30mm, -35mm, 0mm)));
{}{}{}{}{}    place(table);
    emit assembly(foot, up, side, table);
",
        joined("attach", ["foot", "table"], "5mm, 5mm, 0mm", ""),
        joined("attach", ["up", "table"], &format!("5mm + {x}, 5mm + {y}, 0mm"), ""),
        joined("attach", ["side", "table"], "-24mm, 5mm, 3mm", X),
        joined("glue", ["foot", "up"], at, turn),
        joined("glue", ["foot", "side"], "0mm, 5mm, 2mm", X),
    ))
}

// Value: protects=which way the machine goes into its place is found where only one of them works: lowered, it would
// leave behind the part on the wall's pin, which does not go in past the foot, nor lies there first, for it reaches over
// that; pushed onto that pin, it leaves the other one, which is lowered then; where the first pin is in the way of
// that, the part on the wall lies there first, the foot is pushed under its lip from the side, and the other one is
// lowered then; between two blocks, where the foot only goes in from above, nothing helps; without the lip the part on
// the wall lies there first, and the machine is lowered beside it;
// fails_when=only the first of the ways that leave one part behind is tried (no way found for `side`), or one that gets
// off its pin and then up is not seen to get there; why_new=#460; seam=none
#[test]
fn another_way_into_the_place_is_tried() {
    let beside = on_two_pins(false, true);
    assert_goes("a pin beside the way", &beside, &Then(&["up"]));
    let ahead = on_two_pins(true, true);
    assert_goes("a pin in the way", &ahead, &Then(&["up"]));
    assert_eq!(order_of(&ahead).first, ["side"]);
    let blocks = ", pin, lying, move(box(20mm, 5mm, 20mm), 5mm, -5.5mm, 0mm), move(box(20mm, 5mm, 20mm), 5mm, 30.5mm, 0mm), ";
    assert_eq!(ahead.matches(", pin, lying, ").count(), 1, "{ahead}");
    let between = ahead.replace(", pin, lying, ", blocks);
    assert_goes("between two blocks", &between, &NotWith("side"));
    for ahead in [false, true] {
        let found = order_of(&on_two_pins(ahead, false));
        assert_eq!(found.says, Says::Ordered, "{}", found.detail);
        assert_eq!(found.first, ["side"], "{}", found.detail);
    }
}

// Value: protects=what the part from below carries goes in with it: a flange on its neck, though only the neck is
// joined to the table, and a knob over the table that nothing else holds, also in a closed case; fails_when=only the
// joined part is asked (the flange is glued on outside), or the knob is put on nothing before the machine stands;
// why_new=#460; seam=none
#[test]
fn what_it_carries_goes_in_there_too() {
    let flange = machine(&format!(
        "    let foot = box(30mm, 30mm, 14mm);
    let table = reference(cut({SLAB}, move(cylinder(12.4mm, 20mm, z), 15mm, 15mm, -15mm)));
    let neck = move(cylinder(12mm, 14mm, z), 15mm, 15mm, -14mm);
    let flange = move(cylinder(40mm, 4mm, z), 15mm, 15mm, -18mm);
{}{}{}{}    place(table);
    emit assembly(foot, neck, flange, table);
",
        joined("attach", ["foot", "table"], "5mm, 5mm, 0mm", ""),
        joined("attach", ["neck", "table"], "15mm, 15mm, -10mm", ""),
        joined("glue", ["foot", "neck"], "15mm, 15mm, 0mm", ""),
        joined("glue", ["neck", "flange"], "15mm, 15mm, -14mm", ""),
    ));
    assert_goes("a flange on a neck", &flange, &Then(&["flange"]));
    // (Out of the closed case the foot does not get at all, but it begins to.)
    for (what, table) in [
        ("on a slab", SLAB),
        ("in a closed case", &in_a_case("120mm")),
    ] {
        let listed = ["plate, knob, table)", "knob, plate, table)"];
        for src in four_of(&knob_on_the_plate(table), listed) {
            assert_goes(what, &src, &Then(&["plate", "knob"]));
        }
    }
}

/// [`plate_below`] with a hole in the foot, and in that a knob on the plate, which nothing else holds.
fn knob_on_the_plate(table: &str) -> String {
    let own = joined("glue", ["foot", "plate"], "15mm, 15mm, 0mm", "");
    let knob = format!(
        "    let knob = move(cylinder(20mm, 6mm, z), 15mm, 15mm, 0mm);
{}    place(table);",
        joined("glue", ["plate", "knob"], "15mm, 15mm, 0mm", "")
    );
    plate_below(table)
        .replace(&own, "")
        .replace(
            "let foot = box(30mm, 30mm, 14mm);",
            "let foot = cut(box(30mm, 30mm, 14mm), move(cylinder(24mm, 20mm, z), 15mm, 15mm, -1mm));",
        )
        .replace("    place(table);", &knob)
        .replace("assembly(foot, plate, table)", "assembly(foot, plate, knob, table)")
}

// Value: protects=a machine without locators says that a part on the far side is not known to go in, and one on this
// side comes along; fails_when=the first is ORDERED; why_new=that search is one of its own; seam=none
#[test]
fn a_machine_without_locators_leaves_it_open() {
    let machine = |z: &str, neck: &str| {
        format!(
            "struct Bore {{ d: Length, fit: FitClass }}
fn main() {{
    process fdm;
    let foot = cylinder(40mm, 6mm, datum_z());
    let slab = move(bore_hole(cylinder(200mm, 6mm, datum_z()), 9mm, datum_z()), 50mm, 0mm, -6mm);
    provide(slab.inner, Bore {{ d: 9mm, fit: H7 }});
    let table = reference(slab);
    let disc = fuse(move(cylinder(30mm, 6mm, datum_z()), 50mm, 0mm, {z}), move(cylinder(8.9mm, 4mm, datum_z()), 50mm, 0mm, {neck}));
    connect(table.inner, provide(disc.seat, Bore {{ d: 9mm, fit: g6 }}));
    place(table);
    emit assembly(foot, disc, table);
}}
"
        )
    };
    assert_goes("a disc on the table", &machine("0mm", "-4mm"), &AsOne);
    assert_goes(
        "a disc under it",
        &machine("-12mm", "-6mm"),
        &NotWith("disc"),
    );
}

// Value: protects=what goes into the place may scrape along it by as much as two parts beside each other may share
// (1 mm³): a plate 40 mm wide goes up between two blocks under the table that are 39.9 mm apart and 3 mm high (0.28 mm³
// at each), and not between two that are 39 mm apart (9 mm³ at each); fails_when=the 0.01 mm³ of every other way
// holds there, too (no way found for a nut that is 0.06 mm too wide, which anybody puts on), or nothing does;
// why_new=no part went in past a place; seam=none
#[test]
fn it_may_scrape_along_the_place() {
    let between = |x: [&str; 2]| {
        let block = |x: &str| format!("move(box(5mm, 40mm, 3mm), {x}, -5mm, -20mm)");
        let post = |x: &str| format!("move(box(5mm, 5mm, 14mm), {x}, 30mm, -20mm)");
        plate_below(&format!(
            "fuse({SLAB}, {}, {}, {}, {})",
            block(x[0]),
            block(x[1]),
            post(x[0]),
            post(x[1])
        ))
    };
    let wide = between(["-9.95mm", "34.95mm"]);
    assert_goes("39.9 mm apart", &wide, &Then(&["plate"]));
    let narrow = between(["-9.5mm", "34.5mm"]);
    assert_goes("39 mm apart", &narrow, &NotWith("plate"));
}

/// A foot with a stud through the table, and a washer round that under it. A shelf 9 mm under the table leaves 1 mm
/// under the stud, so the washer, 3 mm thick, does not get off it there; it is open at one side, or `shut`.
fn washer_over_a_shelf(shut: bool, beside: &str) -> String {
    let side = match shut {
        true => ", move(box(3mm, 100mm, 12mm), 62mm, -35mm, -22mm)",
        false => "",
    };
    machine(&format!(
        "    let stud = move(cylinder(8mm, 19mm, z), 15mm, 15mm, -18mm);
    let foot = fuse(box(30mm, 30mm, 14mm), stud);
    let hole = move(cylinder(12.4mm, 20mm, z), 15mm, 15mm, -15mm);
    let walls = fuse(move(box(3mm, 100mm, 12mm), -35mm, -35mm, -22mm), move(box(100mm, 3mm, 12mm), -35mm, -35mm, -22mm), move(box(100mm, 3mm, 12mm), -35mm, 62mm, -22mm){side});
    let table = reference(fuse(cut({SLAB}, hole), move(box(100mm, 100mm, 3mm), -35mm, -35mm, -22mm), walls));
    let bore = move(cylinder(8.6mm, 5mm, z), 15mm, 15mm, -14mm);
    let washer = cut(move(cylinder(30mm, 3mm, z), 15mm, 15mm, -13mm), bore);
{}{}{beside}    place(table);
    emit assembly(foot, washer, table);
",
        joined("attach", ["foot", "table"], "5mm, 5mm, 0mm", ""),
        joined("glue", ["table", "washer"], "26mm, 15mm, -10mm", ""),
    ))
}

// Value: protects=a washer that does not get onto the stud any more once the machine stands lies there first, and the
// machine is set into its place over it, in this order of the steps, also beside a spring; where it does not get
// under the table at all no way is found; fails_when=it is put on outside with nothing said of the table, or a machine
// that somebody builds like that is refused (no way found for `washer`); why_new=what lay in the place before the
// machine had no word; seam=none
#[test]
fn a_washer_lies_there_before_the_machine() {
    let open = washer_over_a_shelf(false, "");
    for src in [open.clone(), beside_a_spring(&open, "foot")] {
        let found = order_of(&src);
        assert_eq!(found.says, Says::Ordered, "{}", found.detail);
        assert_eq!(found.first, ["washer"], "{}", found.detail);
        assert_eq!(found.there, Some(Vec::new()), "{}", found.detail);
        let at = |what: &str| {
            found
                .steps
                .find(what)
                .unwrap_or_else(|| panic!("{}", found.steps))
        };
        let lies = at("Put `washer` where it goes in `table`, and hold it there: the machine is set into that over it.");
        assert!(lies < at("Set the machine, as it is now, into its place in `table`"));
    }
    let shut = washer_over_a_shelf(true, "");
    assert_goes("shut in under the table", &shut, &NotWith("washer"));
}

/// A foot with two studs over a channel in the table, 0.2 mm wider and higher than the washers `far` and `near` in it.
/// It is open at the end where `near` is, or `shut`, and the studs end 1 mm over its floor.
fn washers_in_a_channel(shut: bool) -> String {
    let end = match shut {
        true => "fuse(cut(slab, holes), move(box(3mm, 40mm, 16.2mm), 62mm, -5mm, -16.2mm))",
        false => "cut(slab, holes)",
    };
    machine(&format!(
        "    let studs = fuse(move(cylinder(8mm, 13.2mm, z), 0mm, 15mm, -12.2mm), move(cylinder(8mm, 13.2mm, z), 40mm, 15mm, -12.2mm));
    let foot = fuse(move(box(60mm, 30mm, 14mm), -10mm, 0mm, 0mm), studs);
    let holes = fuse(move(cylinder(12.4mm, 20mm, z), 0mm, 15mm, -10.5mm), move(cylinder(12.4mm, 20mm, z), 40mm, 15mm, -10.5mm));
    let slab = cut(move(box(100mm, 100mm, 16.2mm), -35mm, -35mm, -16.2mm), move(box(100mm, 30.2mm, 3.2mm), -20mm, -0.1mm, -13.2mm));
    let table = reference({end});
    let ring = cut(move(cylinder(30mm, 3mm, z), 0mm, 0mm, -13.2mm), move(cylinder(8.6mm, 5mm, z), 0mm, 0mm, -14mm));
    let far = move(ring, 0mm, 15mm, 0mm);
    let near = move(ring, 40mm, 15mm, 0mm);
{}{}{}    place(table);
    emit assembly(foot, far, near, table);
",
        joined("attach", ["foot", "table"], "-8mm, 2mm, 0mm", ""),
        joined("glue", ["table", "far"], "8mm, 15mm, -13.2mm", ""),
        joined("glue", ["table", "near"], "48mm, 15mm, -13.2mm", ""),
    ))
}

/// `src` with a spring that bears on a stand of the table itself: what is in its place stays there.
fn a_spring_on_the_table(src: &str) -> String {
    let (body, rest) = src
        .split_once("    let table = reference(")
        .expect("a table");
    let (table, rest) = rest.split_once(");\n").expect("its end");
    let [pin, stand, wall, cap, bore] = coil();
    let glue = joined("glue", ["table", "coil_cap"], "-256mm, 12mm, 36mm", "");
    let src = format!(
        "{body}    let coil_pin = {pin};
    let table = reference(fuse({table}, {stand}, {wall}, coil_pin));
{rest}"
    );
    let more = format!(
        "    let coil_bore = {bore};
    let coil_cap = cut({cap}, coil_bore);
{glue}{}    emit assembly(foot, coil_cap, ",
        spring_on("table")
    );
    assert_eq!(src.matches("    emit assembly(foot, ").count(), 1, "{src}");
    src.replace("    emit assembly(foot, ", &more)
}

// Value: protects=what lies in the place first goes in there in an order of its own: the washer at the far end of a
// channel under the table before the one at its open end, whichever is listed first, and each toward -X out of the bare
// table, not off the stud; in a channel that is shut no way is found; fails_when=each is only asked past the empty
// table (`near` is put in first and blocks `far`); why_new=one washer lay there; seam=none
#[test]
fn what_lies_there_first_goes_in_in_an_order_of_its_own() {
    let listed = ["far, near, table)", "near, far, table)"];
    for src in four_of(&washers_in_a_channel(false), listed) {
        let found = order_of(&src);
        assert_eq!(found.says, Says::Ordered, "{}", found.detail);
        assert_eq!(found.first, ["far", "near"], "{}", found.detail);
        let at = |what: &str| {
            let at = found.steps.find(what);
            at.unwrap_or_else(|| panic!("no {what:?}: {}", found.steps))
        };
        assert!(at("Put `far` where") < at("Put `near` where"));
        assert!(at("Put `near` where") < at("Set the machine, as it is now"));
    }
    for src in four_of(&washers_in_a_channel(true), listed) {
        assert_eq!(order_of(&src).says, Says::NotFound, "{src}");
    }
}

// Value: protects=where a spring bears on the table, so that the machine is put together in its place, the washers still
// lie there before the foot is set over them, in their order, and one that is shut in is not found a way;
// fails_when=the search with springs keeps table and foot where they are and does not get the washer from between them
// (no way found, for a machine that anybody can build); why_new=the spring stood on the machine; seam=none
#[test]
fn a_washer_lies_there_first_where_a_spring_bears_on_the_table() {
    for (src, first) in [
        (washer_over_a_shelf(false, ""), &["washer"][..]),
        (washers_in_a_channel(false), &["far", "near"]),
    ] {
        let src = a_spring_on_the_table(&src);
        let turned = src.replace("(foot, coil_cap, ", "(foot, ");
        let turned = turned.replace("table);\n}", "table, coil_cap);\n}");
        assert_ne!(src, turned);
        for src in [src, turned] {
            let found = order_of(&src);
            assert_eq!(found.says, Says::Ordered, "{}\n{src}", found.detail);
            assert_eq!(found.first, first, "{}", found.detail);
            let set = found
                .steps
                .find("Set the machine, as it is now, into its place");
            let lies = found.steps.find("the machine is set into that over it.");
            let cap = found.steps.find("Bring `coil_cap` in");
            assert!(lies < set && set < cap, "{}", found.steps);
        }
    }
    let shut = a_spring_on_the_table(&washer_over_a_shelf(true, ""));
    assert_goes("shut in under the table", &shut, &NotWith("washer"));
}

/// A nut in a slot of the table, which it gets into only from above at one end, and a foot over it with a peg in the
/// table, which reaches over that end, too, if it is `covered`. Two bolts from above hold them together.
fn nut_in_a_slot(covered: bool, on: &str) -> String {
    let (x, wide) = if covered { (-32, 62) } else { (0, 30) };
    let two = |d: &str, z: i32| {
        format!("fuse(move(cylinder({d}, 20mm, z), 9mm, 15mm, {z}mm), move(cylinder({d}, 20mm, z), 21mm, 15mm, {z}mm))")
    };
    machine(&format!(
        "    let slot = fuse(move(box(64mm, 6mm, 12mm), -30mm, 12mm, -11mm), move(box(64mm, 12mm, 5mm), -30mm, 9mm, -10mm), move(box(28mm, 12mm, 12mm), -30mm, 9mm, -10mm));
    let slab = move(box(100mm, 100mm, 20mm), -35mm, -35mm, -20mm);
    let table = reference(cut(slab, fuse(slot, move(cylinder(4.4mm, 6mm, z), 15mm, 4mm, -5mm))));
    let peg = move(cylinder(4mm, 5mm, z), 15mm, 4mm, -4mm);
    let foot = cut(fuse(move(box({wide}mm, 30mm, 8mm), {x}mm, 0mm, 0mm), peg), {});
    let nut = cut(move(box(26mm, 11mm, 4mm), 2mm, 9.5mm, -9mm), {});
    let a = move(m, 9mm, 15mm, 0mm);
    let b = move(m, 21mm, 15mm, 0mm);
    bolt(provide(nut.a, Seat {{ d: 1mm }}, a), provide(foot.a, Seat {{ d: 1mm }}, a), cap_screw(M3, 16));
    bolt(provide(nut.b, Seat {{ d: 1mm }}, b), provide(foot.b, Seat {{ d: 1mm }}, b), cap_screw(M3, 16));
{}{on}    place(table);
    emit assembly(foot, nut, table);
",
        two("3.4mm", -5),
        two("2.5mm", -15),
        joined("attach", ["foot", "table"], "28mm, 28mm, 0mm", ""),
    ))
}

// Value: protects=the bolts into a nut that lies in a slot of the table go in when the machine stands over it: the nut is
// laid there first where the foot covers its way in, and pushed there later where it does not; fails_when=the bolts are
// put in before, into a nut that is not there (or keep the machine from being set over that: no way found);
// why_new=nothing was fastened to what lay there first; seam=none
#[test]
fn the_bolts_into_what_lies_there_go_in_when_the_machine_stands() {
    let listed = ["(foot, nut, table)", "(foot, table, nut)"];
    let on = joined("attach", ["nut", "table"], "2mm, 11mm, -9mm", "");
    for on in ["", &on] {
        for src in four_of(&nut_in_a_slot(true, on), listed) {
            let found = order_of(&src);
            assert_eq!(found.says, Says::Ordered, "{}\n{src}", found.detail);
            assert_eq!(found.first, ["nut"], "{}", found.detail);
            let set = found
                .steps
                .find("Set the machine, as it is now, into its place");
            let bolts = found.steps.find("Put in 2 x ISO 4762 M3x16");
            assert!(set.is_some() && set < bolts, "{}", found.steps);
        }
        for src in four_of(&nut_in_a_slot(false, on), listed) {
            assert_goes("a nut that gets there later", &src, &Then(&["nut"]));
        }
    }
}

// Value: protects=a washer cut out round the sheet of a handle under the table, whose lower plate it reaches over, is
// pushed there from the side, so before the stud comes down through it, and the nut goes on when the machine stands
// there; fails_when=the washer is put on the stud outside of the table (all of it ORDERED before #460), or no way is
// found for it; why_new=the washer over a shelf has no nut, and may lie
// down on that; seam=none
#[test]
fn a_washer_that_no_longer_passes_once_the_leg_stands_lies_there_first() {
    let src = machine(&format!(
        "    let thread = move(rotate(printed_thread(6mm, 1mm, 6mm), 1, 0, 0, 180deg), 15mm, 15mm, -13mm);
    let foot = fuse(box(30mm, 30mm, 14mm), move(cylinder(5mm, 13.2mm, z), 15mm, 15mm, -13.1mm), thread);
    let slab = cut({SLAB}, move(cylinder(9mm, 20mm, z), 15mm, 15mm, -15mm));
    let handle = fuse(move(box(20mm, 2mm, 6mm), 23mm, 14mm, -15.5mm), move(box(20mm, 10mm, 2mm), 23mm, 10mm, -17mm));
    let table = reference(fuse(slab, handle));
    let round = cut(move(cylinder(28mm, 3mm, z), 15mm, 15mm, -13mm), move(cylinder(7mm, 5mm, z), 15mm, 15mm, -14mm));
    let washer = cut(round, move(box(20mm, 3mm, 5mm), 22mm, 13.5mm, -14mm));
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 5mm), 1, 0, 0, 180deg), 15mm, 15mm, -13.2mm);
    let nut = cut(move(cylinder(12mm, 5mm, z), 15mm, 15mm, -18.2mm), hole);
    screw(hole, thread, turning(hole));
    let at = move(rotate(m, 1, 0, 0, 180deg), 15mm, 15mm, -10mm);
    let bore = Panel {{ d: 7mm, t: 3mm }};
    panel_mount(provide(table.w, bore, at), provide(washer.w, bore, at));
{}    place(table);
    emit assembly(foot, washer, nut, table);
",
        joined("attach", ["foot", "table"], "5mm, 5mm, 0mm", ""),
    ));
    assert_goes("a washer round a handle", &src, &Then(&["nut"]));
    assert_eq!(order_of(&src).first, ["washer"]);
}

// Value: protects=what comes in round something of the place does so by itself: a shelf under the table lets the
// plate 23 mm down and then aside, and the mast and the arm of the machine are on it before it is set onto the table;
// fails_when=a place to turn is only looked for when nothing else leaves any more: then the mast and the arm go in on
// the table, or the plate is led through a list of tilted poses; why_new=nothing had to turn aside in a place; seam=none
#[test]
fn it_comes_in_round_what_is_under_the_table() {
    let shelf = "move(box(70mm, 100mm, 3mm), -35mm, -35mm, -40mm), move(box(5mm, 100mm, 40mm), -35mm, -35mm, -40mm)";
    let more = format!(
        "    let mast = move(box(10mm, 10mm, 40mm), 0mm, 0mm, 14mm);
    let arm = move(box(60mm, 10mm, 6mm), 0mm, 0mm, 54mm);
{}{}    place(table);",
        joined("glue", ["foot", "mast"], "5mm, 5mm, 14mm", ""),
        joined("glue", ["mast", "arm"], "5mm, 5mm, 54mm", ""),
    );
    let src = plate_below(&format!("fuse({SLAB}, {shelf})"))
        .replace("    place(table);", &more)
        .replace("assembly(foot, plate,", "assembly(foot, mast, arm, plate,");
    let found = order_of(&src);
    let plate = Some(vec!["plate".to_string()]);
    assert_eq!(
        (found.says, found.there),
        (Says::Ordered, plate),
        "{}",
        found.detail
    );
    let way = found.steps.lines().find(|l| l.contains("Bond `plate`"));
    let way = way.unwrap_or_else(|| panic!("no step for the plate: {}", found.steps));
    assert!(way.contains("moving toward −X, then "), "{way}");
    assert!(way.contains(" mm up (+Z) into place"), "{way}");
}

/// Beside the machine: the pin in a spring, the stand and the wall round that, and the cap on it with its bore.
fn coil() -> [String; 5] {
    [
        "move(cylinder(13mm, 34mm, z), 12mm, 12mm, 4mm)",
        "box(48mm, 24mm, 4mm)",
        "move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm)",
        "move(box(48mm, 24mm, 4mm), 0mm, 0mm, 36mm)",
        "move(cylinder(13.6mm, 5mm, z), 12mm, 12mm, 36mm)",
    ]
    .map(|s| format!("move({s}, -300mm, 0mm, 0mm)"))
}

/// The spring between the part `stand` and its cap.
fn spring_on(stand: &str) -> String {
    format!(
        "    let seat = provide({stand}.seat, Seat {{ d: 18mm }}, coil_pin);
    let rod = provide({stand}.rod, Seat {{ d: 13mm }}, coil_pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(seat, provide(coil_cap.seat, Seat {{ d: 18mm }}, coil_bore), coil, spring_rod(rod, 0.7mm));\n"
    )
}

/// `src` with a cap on a spring beside it, on a stand that is glued to its part `first`: the other search.
fn beside_a_spring(src: &str, first: &str) -> String {
    let [pin, stand, wall, cap, bore] = coil();
    let more = format!(
        "    let coil_pin = {pin};
    let coil_bore = {bore};
    let coil_stand = fuse({stand}, {wall}, coil_pin);
    let coil_cap = cut({cap}, coil_bore);
{}{}{}    emit assembly({first}, coil_stand, coil_cap, ",
        joined("glue", [first, "coil_stand"], "-256mm, 12mm, 0mm", ""),
        joined("glue", ["coil_stand", "coil_cap"], "-256mm, 12mm, 36mm", ""),
        spring_on("coil_stand"),
    );
    let first_of_all = format!("    emit assembly({first}, ");
    assert_eq!(src.matches(&first_of_all).count(), 1, "{src}");
    src.replace(&first_of_all, &more)
}

// Value: protects=the search with springs says the same of what comes along and what does not, though the spring stands
// apart from all of that; fails_when=only the rigid search asks (ORDERED for the closed box); why_new=it takes the
// machine apart by itself; seam=none
#[test]
fn a_spring_beside_it_changes_nothing() {
    let thin = "move(box(100mm, 100mm, 4mm), -35mm, -35mm, -4mm)";
    for (what, src, first, goes) in [
        (
            "a disc",
            screwed_from_below(thin, ""),
            "foot",
            Then(&["disc", "s"]),
        ),
        (
            "a closed box",
            plate_below(CLOSED),
            "foot",
            NotWith("plate"),
        ),
        ("a bracket on hooks", on_hooks("case, hung"), "case", AsOne),
        (
            "another way",
            on_two_pins(false, true),
            "foot",
            Then(&["up"]),
        ),
    ] {
        assert_goes(what, &beside_a_spring(&src, first), &goes);
    }
}

// Value: protects=a chain is laid into its track outside, and the plate that holds the track from under the table goes
// in after it, when the machine stands there; fails_when=the plate is put on before the chain, outside (no step for
// the place), or keeps the chain out; why_new=the chain has a proof of its own that knows no place; seam=none
#[test]
fn a_plate_under_the_table_goes_in_after_the_chain() {
    let edits = [
        (
            "    let chain = assembly(",
            "    let under = -(4mm + j.receiver_bottom) - 7.5mm;
    let at = move(cylinder(1mm, 1mm, datum_z()), -58mm, -42mm, under);
    let bore = move(cylinder(8.6mm, 14mm, datum_z()), -58mm, -42mm, under - 13mm);
    let table = reference(cut(move(box(200mm, 200mm, 12mm), -100mm, -100mm, under - 12mm), bore));
    let neck = move(cylinder(8mm, 12mm, datum_z()), -58mm, -42mm, under - 12mm);
    let plate = fuse(neck, move(cylinder(20mm, 3mm, datum_z()), -58mm, -42mm, under - 15mm));
    glue(provide(track.neck, Seat { d: 1mm }, at), provide(plate.neck, Seat { d: 1mm }, at));
    let rim = move(at, 7mm, 0mm, -12mm);
    attach(provide(plate.rim, Seat { d: 1mm }, rim), provide(table.rim, Seat { d: 1mm }, rim));
    place(table);
    let chain = assembly(",
        ),
        (
            "b5, a6, b7);\n    chain.material",
            "b5, a6, b7, plate, table);\n    chain.material",
        ),
    ];
    let example = include_str!("../../../examples/stand_in_chain.datum").to_string();
    let src = edits.into_iter().fold(example, |src, (from, to)| {
        assert_eq!(src.matches(from).count(), 1, "the example changed: {from}");
        src.replace(from, to)
    });
    assert_goes("a plate under the table", &src, &Then(&["plate"]));
}

// Value: protects=a machine with a living hinge says that what is glued on from under the table is not proven to go in,
// and one with a leg on the table is ordered; fails_when=the first is ORDERED; why_new=a hinge has an order of its own,
// which left the place out; seam=none
#[test]
fn beside_a_living_hinge_it_is_left_open() {
    let clip = include_str!("../../../examples/printed_living_hinge.datum");
    let end = "    return assembly(base, lid);";
    assert_eq!(clip.matches(end).count(), 1, "the example changed");
    let with = |part: &str| {
        let more = format!(
            "    let slab = move(box(30mm, 60mm, 4mm), -64mm, -30mm, -4mm);
    let table = reference(cut(slab, move(cylinder(8.6mm, 8mm, datum_z()), -44mm, 0mm, -6mm)));
    let leg = {part};
    let link = fuse(leg, move(box(20mm, 6mm, 4mm), -44mm, -3mm, 0mm));
    let side = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, -90deg), -24mm, 0mm, 2mm);
    let foot = move(cylinder(1mm, 1mm, datum_z()), -50mm, 0mm, 0mm);
    glue(provide(base.side, WebEnd {{ w: 8mm }}, side), provide(link.side, WebEnd {{ w: 8mm }}, side));
    attach(provide(link.foot, WebEnd {{ w: 8mm }}, foot), provide(table.foot, WebEnd {{ w: 8mm }}, foot));
    place(table);
    return assembly(base, lid, link, table);"
        );
        clip.replace(end, &more)
    };
    let peg = "move(cylinder(8mm, 6mm, datum_z()), -44mm, 0mm, -3mm)";
    assert_eq!(order_of(&with(peg)).says, Says::Ordered);
    let flange = "fuse(move(cylinder(8mm, 10mm, datum_z()), -44mm, 0mm, -7mm), move(cylinder(20mm, 3mm, datum_z()), -44mm, 0mm, -7mm))";
    let found = order_of(&with(flange));
    assert_eq!(found.says, Says::NotMeasured, "{}", found.detail);
    assert!(
        found.detail.contains("from the far side"),
        "{}",
        found.detail
    );
}

/// What is beside the foot of a machine that is drawn, at one of its four sides.
#[derive(Clone, Copy, PartialEq)]
enum Beside {
    Nothing,
    /// On the table.
    Leg,
    /// In a hole of the table, from above.
    Peg,
    /// Through a hole of the table from below, with a flange under it.
    Flanged,
}

/// What is under the table: `None`: nothing at all; a floor so far (mm) below it, in the place as well.
type Under = Option<u64>;

/// A machine on a table 10 mm thick, turned about `tilt` (an axis and an angle) as a whole.
fn drawn(sides: [Beside; 4], under: Under, tilt: &str) -> String {
    let (mut parts, mut mates, mut holes) = (String::new(), String::new(), String::new());
    let mut members = String::from("foot");
    for (k, side) in sides.into_iter().enumerate() {
        // The block of 20 mm at that side of the foot, which is 30 mm wide, and a pin that touches it there.
        let [x, y] = [[30, 5], [5, 30], [-20, 5], [5, -20]][k];
        let [cx, cy] = [[34, 15], [15, 34], [-4, 15], [15, -4]][k];
        let disc = |d: &str, from: i32, to: i32| {
            let long = to - from;
            format!("move(cylinder({d}, {long}mm, z), {cx}mm, {cy}mm, {from}mm)")
        };
        let block = format!("move(box(20mm, 20mm, 14mm), {x}mm, {y}mm, 0mm)");
        let (own, on) = match side {
            Beside::Nothing => continue,
            Beside::Leg => (block, [x + 1, y + 1, 0]),
            Beside::Peg => (
                format!("fuse({block}, {})", disc("8mm", -8, 1)),
                [x + 1, y + 1, 0],
            ),
            Beside::Flanged => (
                format!("fuse({}, {})", disc("8mm", -14, 8), disc("16mm", -14, -10)),
                [cx + 6, cy, -10],
            ),
        };
        if side != Beside::Leg {
            holes += &format!(", {}", disc("8.6mm", -11, 1));
        }
        let turn = if k % 2 == 0 { X } else { Y };
        let beside = [[30, 15, 4], [15, 30, 4], [0, 15, 4], [15, 0, 4]][k];
        parts += &format!("    let p{k} = askew({own});\n");
        let turned = format!("rotate(m, {turn})");
        for (to, marker, [u, v, w]) in [("foot", turned.as_str(), beside), ("table", "m", on)] {
            mates += &format!(
                "    let i{k}{to} = askew(move({marker}, {u}mm, {v}mm, {w}mm));
    glue(provide({to}.i{k}, Seat {{ d: 1mm }}, i{k}{to}), provide(p{k}.{to}, Seat {{ d: 1mm }}, i{k}{to}));\n"
            );
        }
        members += &format!(", p{k}");
    }
    let mut places = String::from("    place(table);\n");
    let mut there = String::from(", table");
    if let Some(gap) = under {
        parts += &format!(
            "    let floor = reference(askew(move(box(140mm, 140mm, 5mm), -55mm, -55mm, -{}mm)));
    let post = reference(askew(move(box(5mm, 5mm, {gap}mm), -50mm, -50mm, -{}mm)));\n",
            gap + 15,
            gap + 10,
        );
        mates += &format!(
            "    let low = askew(move(m, -48mm, -48mm, -{}mm));
    let high = askew(move(m, -48mm, -48mm, -10mm));
    glue(provide(floor.post, Seat {{ d: 1mm }}, low), provide(post.floor, Seat {{ d: 1mm }}, low));
    glue(provide(table.post, Seat {{ d: 1mm }}, high), provide(post.table, Seat {{ d: 1mm }}, high));\n",
            gap + 10
        );
        places += "    place(union(floor, post));\n";
        there += ", floor, post";
    }
    let main = machine(&format!(
        "    let slab = move(box(130mm, 130mm, 10mm), -50mm, -50mm, -10mm);
    let table = reference(askew(cut(slab, fuse(move(cylinder(1mm, 1mm, z), -40mm, -40mm, -0.5mm), move(cylinder(1mm, 1mm, z), -44mm, -40mm, -0.5mm){holes}))));
    let foot = askew(box(30mm, 30mm, 14mm));
    let on = askew(move(m, 5mm, 5mm, 0mm));
    attach(provide(foot.on, Seat {{ d: 1mm }}, on), provide(table.on, Seat {{ d: 1mm }}, on));
{parts}{mates}{places}    emit assembly({members}{there});
"
    ));
    main.replacen(
        "fn main()",
        &format!("fn askew(s: Solid) -> Solid {{ return rotate(s, {tilt}); }}\nfn main()"),
        1,
    )
}

// Value: protects=random machines on a table, however they stand: what is set on the table or has a peg in it comes
// along; what reaches through it with a flange underneath goes in from there, where the floor is far enough down for all
// of it to come out of its hole, and else no way is found; fails_when=a way is only looked for along the axes of the
// world, a part that comes along stays behind, or one that does not is put on outside; why_new=#460; seam=none
#[test]
fn a_random_machine_leaves_behind_what_has_a_flange_under_the_table() {
    let by_hand = std::env::var("DATUM_WAYS_KNOWN").ok();
    let many: u64 = by_hand.and_then(|n| n.parse().ok()).unwrap_or(10);
    assert!(
        many > 0,
        "DATUM_WAYS_KNOWN: how many machines, at least one"
    );
    let mut wrong = Vec::new();
    for seed in 1..=many {
        let mut random = Random(seed);
        let kinds = [Beside::Nothing, Beside::Leg, Beside::Peg, Beside::Flanged];
        let sides = [(); 4].map(|()| kinds[random.below(4) as usize]);
        // (Out of the table it is 18 mm farther down, and reaches 22 mm under that.)
        let under = [None, Some(9), Some(40)][random.below(3) as usize];
        let turns = [
            "0, 0, 1, 0deg",
            "3, 1, 2, 37deg",
            "1, 0, 0, 90deg",
            "1, 2, 0, 180deg",
        ];
        let src = drawn(sides, under, turns[random.below(4) as usize]);
        let found = order_of(&src);
        let mut behind: Vec<String> = (0..4)
            .filter(|&k| sides[k] == Beside::Flanged)
            .map(|k| format!("p{k}"))
            .collect();
        let shut = !behind.is_empty() && under == Some(9);
        let right = match (shut, &found.there) {
            (true, _) => found.says == Says::NotFound,
            (false, there) => {
                let mut there = there.clone().unwrap_or_default();
                there.sort();
                behind.sort();
                found.says == Says::Ordered && there == behind
            }
        };
        if !right {
            wrong.push(format!(
                "{seed}: {behind:?}, {under:?}: {}\n{src}",
                found.detail
            ));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
