//! What holds a bolt, and whether there is a place for it at all: against hand geometry of an M3 cap screw
//! (head 5.5 mm, core 2.375 mm, pitch 0.5 mm) through a lid from z = 0 up into a base below it.

mod common;

use common::bolts::{design, ordered};
use datum_core::assembly::{build_graph, solve};
use datum_core::assembly_export::plan_assembly_export;
use datum_core::geom::GeometryBackend;
use datum_core::insertion::OrderOutcome;
use datum_occt::OcctBackend;

/// The round hole (diameter, from, to) at `x`.
fn hole(x: f64, [d, from, to]: [f64; 3]) -> String {
    format!("move(bar({d}mm, {from}mm, {to}mm), {x}mm, 0mm, 0mm)")
}

/// A plate 40 mm wide between two heights, less these holes.
fn plate([from, to]: [f64; 2], holes: &[String]) -> String {
    let whole = format!("plate(40mm, {from}mm, {to}mm)");
    match holes {
        [] => whole,
        [one] => format!("cut({whole}, {one})"),
        all => format!("cut({whole}, union({}))", all.join(", ")),
    }
}

/// A bolt with these further arguments between the two, with a locator at `x`, or without one.
fn bolted(base: &str, lid: &str, bolt: &str, at: Option<f64>) -> String {
    let (marker, by) = match at {
        Some(x) => (
            format!("let spot = move(cylinder(3mm, 1mm, datum_z()), {x}mm, 0mm, 0mm);"),
            ", spot",
        ),
        None => (String::new(), ""),
    };
    format!(
        "let base = {base}; let lid = {lid}; {marker} \
         bolt(provide(base.h, Hole {{ d: 3mm }}{by}), provide(lid.h, Hole {{ d: 3mm }}{by}), {bolt}); \
         return assembly(base, lid);"
    )
}

/// A base 20 mm high with this hole, and a lid so thick with a clearance hole over it.
fn stack(deep: [f64; 3], thick: f64, bolt: &str, at: Option<f64>) -> String {
    let base = plate([-20.0, 0.0], &[hole(8.0, deep)]);
    let lid = plate([0.0, thick], &[hole(8.0, [3.4, -1.0, thick + 1.0])]);
    bolted(&base, &lid, bolt, at.map(|_| 8.0))
}

const TAPPED: [f64; 3] = [2.5, -15.0, 1.0];
const M3X12: &str = "cap_screw(M3, 12)";
/// With a locator and without one.
const BOTH: [Option<f64>; 2] = [None, Some(8.0)];

fn is(body: &str, outcome: OrderOutcome, why: &str) {
    let order = ordered(body);
    assert_eq!(order.outcome, outcome, "{body}: {}", order.detail);
    assert!(order.detail.contains(why), "{body}: {}", order.detail);
}

/// The warnings for what holds the bolts of an ordered assembly.
fn warned(body: &str) -> Vec<String> {
    let d = design(body);
    let order = ordered(body);
    assert!(order.is_ordered(), "{body}: {}", order.detail);
    let warnings = order.grip_warnings(&d, &build_graph(&d));
    warnings.into_iter().map(|w| w.message).collect()
}

/// That there is just one warning, with all of these words, or none.
fn warns(body: &str, words: &[&str]) {
    let told = warned(body);
    assert_eq!(
        told.len(),
        usize::from(!words.is_empty()),
        "{body}: {told:?}"
    );
    for word in words {
        assert!(told[0].contains(word), "{body}: no {word:?} in {told:?}");
    }
}

// Value: protects=a bolt without a locator that has no place in its two parts is refused, and told which of the two
// it is; fails_when=its length alone is judged where no place was found, so a lid that nothing holds, or two parts whose
// holes are out of line, are ordered; why_new=#256 and #300; seam=the holes are made here; no_claim=STL parts
#[test]
fn a_bolt_with_no_place_at_all_is_refused() {
    let tapped = plate([-20.0, 0.0], &[hole(8.0, TAPPED)]);
    let lid = |d: f64, x: f64| plate([0.0, 5.0], &[hole(x, [d, -1.0, 6.0])]);
    let falls = "its head falls through `lid`";
    let washer = "cap_screw(M3, 12), plain_washer(M3)";
    let square = |x: f64, [from, to]: [f64; 2]| {
        let [left, high] = [x - 1.6, to - from];
        format!("move(box(3.2mm, 3.2mm, {high}mm), {left}mm, -1.6mm, {from}mm)")
    };
    // (Of 3.2 mm squares so far out of line 3.2 less that is left, and the core is 2.375 wide.)
    let out_of_line = |by: f64| {
        let base = plate([-3.0, 0.0], &[square(-8.0, [-4.0, 1.0])]);
        let lid = plate([0.0, 3.0], &[square(-8.0 + by, [-1.0, 4.0])]);
        bolted(&base, &lid, "cap_screw(M3, 8)", None)
    };
    let nowhere = "nowhere does its shank get through `lid`";
    let blocked = OrderOutcome::Blocked;
    is(
        &bolted(&tapped, &lid(8.0, 8.0), M3X12, None),
        blocked,
        falls,
    );
    is(
        &bolted(&tapped, &lid(8.0, 8.0), washer, None),
        blocked,
        falls,
    );
    is(
        &bolted(&tapped, &lid(3.4, -8.0), M3X12, None),
        blocked,
        nowhere,
    );
    is(&out_of_line(1.0), blocked, nowhere);
    let ordered = OrderOutcome::Ordered;
    is(&bolted(&tapped, &lid(3.4, 8.0), M3X12, None), ordered, "");
    is(&bolted(&tapped, &lid(6.5, 8.0), washer, None), ordered, "");
    is(&out_of_line(0.2), ordered, "");
}

// Value: protects=a bolt without a locator that meets the floor of its hole before its head is down is refused, and is
// undecided where another of its holes is deep enough; fails_when=only a bolt with a locator is moved into its hole;
// why_new=#257; seam=the holes are made here; no_claim=a floor that is no plane
#[test]
fn a_bolt_on_the_floor_of_its_hole_is_refused() {
    // (Under a lid of 5 mm 7 mm of it are in the base.)
    let floor = "from under its head to the floor it is 8 mm";
    for wide in [2.5, 3.4] {
        let short = stack([wide, -3.0, 1.0], 5.0, M3X12, None);
        is(&short, OrderOutcome::Blocked, floor);
        let deep = stack([wide, -7.0, 1.0], 5.0, M3X12, None);
        is(&deep, OrderOutcome::Ordered, "");
    }
    let two = [hole(8.0, [3.4, -3.0, 1.0]), hole(-8.0, [3.4, -15.0, 1.0])];
    let lid = [8.0, -8.0].map(|x| hole(x, [3.4, -1.0, 6.0]));
    let body = bolted(
        &plate([-20.0, 0.0], &two),
        &plate([0.0, 5.0], &lid),
        M3X12,
        None,
    );
    is(
        &body,
        OrderOutcome::Indeterminate,
        "it holds at one of the holes",
    );
}

// Value: protects=a bolt is refused with less than one turn in its thread and warned about with less than its diameter,
// with a locator and without one, and equal ones are told once with their number; fails_when=every depth over the
// kernel's noise is enough; why_new=#219; seam=the depth is that of hand geometry; no_claim=how much a thread carries
#[test]
fn a_bolt_has_to_be_as_deep_in_its_thread_as_it_is_wide() {
    for at in BOTH {
        let lid = |thick: f64| stack(TAPPED, thick, M3X12, at);
        let shallow = "less than one turn (0.5 mm). It is 12 mm long: take a length of 16 mm";
        is(&lid(11.9), OrderOutcome::Blocked, shallow);
        is(&lid(11.501), OrderOutcome::Blocked, "less than one turn");
        warns(
            &lid(11.5),
            &[
                "only 0.5 mm in the thread in `base`",
                "take a length of 16 mm",
            ],
        );
        warns(
            &lid(9.1),
            &[
                "only 2.9 mm in the thread",
                "`lid`",
                "take a length of 16 mm",
            ],
        );
        warns(&lid(9.0), &[]);
        // (A thread of 2 mm over a wide bore: a longer bolt is no help.)
        let base = plate(
            [-20.0, 0.0],
            &[hole(8.0, [2.5, -3.0, 1.0]), hole(8.0, [9.0, -21.0, -2.0])],
        );
        let clear = plate([0.0, 5.0], &[hole(8.0, [3.4, -1.0, 6.0])]);
        let thin = bolted(&base, &clear, M3X12, at);
        warns(
            &thin,
            &[
                "only 2 mm in the thread",
                "the thread there is only 2 mm long",
            ],
        );
    }
    let twice = [8.0, -8.0].map(|x| hole(x, TAPPED));
    let clear = [8.0, -8.0].map(|x| hole(x, [3.4, -1.0, 11.0]));
    let two = format!(
        "let base = {}; let lid = {}; for x in [8mm, -8mm] {{ let spot = move(cylinder(3mm, 1mm, datum_z()), x, 0mm, 0mm); \
         bolt(provide(base.h, Hole {{ d: 3mm }}, spot), provide(lid.h, Hole {{ d: 3mm }}, spot), {M3X12}); }} \
         return assembly(base, lid);",
        plate([-20.0, 0.0], &twice),
        plate([0.0, 10.0], &clear)
    );
    warns(&two, &["the 2 bolts `M3x12`", "are only 2 mm"]);
}

// Value: protects=a bolt in a hole wider than its thread is told to hold nothing, a nut or an insert that is stated
// ends that, and the bolt has to get as far into that as it must; fails_when=nothing is said, or a nut that the bolt
// does not reach is taken for one that holds; why_new=#204; seam=the parts are hand geometry; no_claim=room for a
// spanner, or whether the insert fits its hole
#[test]
fn a_nut_or_an_insert_is_stated_or_missed() {
    let with = |more: &str| format!("{M3X12}, {more}");
    for at in BOTH {
        // Through a base of 4 mm under a lid of 5 mm: 3 mm come out, and a nut is 2.4 mm high.
        let through = |lid: f64, bolt: &str| {
            let base = plate([-4.0, 0.0], &[hole(8.0, [3.4, -5.0, 1.0])]);
            let lid = plate([0.0, lid], &[hole(8.0, [3.4, -1.0, lid + 1.0])]);
            bolted(&base, &lid, bolt, at.map(|_| 8.0))
        };
        warns(
            &through(5.0, M3X12),
            &[
                "nothing that is modelled holds",
                "hex_nut(M3)",
                "thread_insert(M3, <length>)",
            ],
        );
        warns(&through(5.0, &with("hex_nut(M3)")), &[]);
        warns(&through(5.0, &with("hex_nut(M3), plain_washer(M3)")), &[]);
        warns(
            &through(6.6, &with("hex_nut(M3)")),
            &[
                "only 1.4 mm in the nut under `base`",
                "take a length of 16 mm",
            ],
        );
        let nut = "of it are in the nut under `base`";
        is(
            &through(7.8, &with("hex_nut(M3)")),
            OrderOutcome::Blocked,
            nut,
        );
        let none = "nothing of it is in the nut under `base`";
        is(
            &through(8.5, &with("hex_nut(M3)")),
            OrderOutcome::Blocked,
            none,
        );
        // A trap from below, 3 mm deep: the nut sits 1 mm under the top of the base.
        let trap = [hole(8.0, [3.4, -5.0, 1.0]), hole(8.0, [6.5, -5.0, -1.0])];
        let clear = plate([0.0, 8.5], &[hole(8.0, [3.4, -1.0, 9.5])]);
        let trap = bolted(&plate([-4.0, 0.0], &trap), &clear, &with("hex_nut(M3)"), at);
        warns(&trap, &[]);
        // An insert flush with the top of the base: under a lid of 5 mm the bolt goes through all of it.
        let insert = |thick: f64, long: f64| {
            let bolt = with(&format!("thread_insert(M3, {long}mm)"));
            stack([4.2, -15.0, 1.0], thick, &bolt, at)
        };
        warns(&insert(5.0, 5.7), &[]);
        warns(
            &insert(10.0, 5.7),
            &[
                "only 2 mm in the insert in `base`",
                "take a length of 16 mm",
            ],
        );
        is(
            &insert(11.8, 5.7),
            OrderOutcome::Blocked,
            "in the insert in `base`",
        );
    }
}

// Value: protects=the nut and the insert of a bolt are in its mounting step and in the list of what to buy;
// fails_when=somebody who builds the machine is not told of them; why_new=#204; seam=none; no_claim=drawings of the steps
#[test]
fn a_nut_or_an_insert_is_listed_and_mounted() {
    for (bolt, step, designation) in [
        (
            "cap_screw(M3, 30), hex_nut(M3)",
            "Put in 1 x ISO 4762 M3x30, with its nut ISO 4032 M3 under `base`, and tighten",
            "M3",
        ),
        (
            "cap_screw(M3, 12), plain_washer(M3), thread_insert(M3, 5.7mm)",
            "Put in 1 x ISO 4762 M3x12, with ISO 7089 M3 under the head, into its thread insert M3x5.7 in \
             `base` (which goes in first), and tighten",
            "M3x5.7",
        ),
    ] {
        let body = stack([4.2, -21.0, 1.0], 5.0, bolt, Some(8.0));
        let (d, order) = (design(&body), ordered(&body));
        let g = build_graph(&d);
        let told = datum_core::mounting::instructions(&d, &g, &solve(&d, &g), &order).render();
        assert!(told.contains(step), "{told}");
        let bom = datum_core::bom::Bom::of(&d);
        let listed = |l: &datum_core::bom::BomLine| l.designation == designation && l.qty == 1;
        assert!(bom.lines.iter().any(listed), "{bom:?}");
    }
}

// Value: protects=a bolt without a locator is drawn in the hole it was measured in, with its head on the lid whatever that
// is made of, and on top of the stack where its holes differ; fails_when=it stands on the stack's axis with its head
// inside a lid that is a cut part; why_new=#259; seam=the STEP's bodies are measured; no_claim=which of equal holes
#[test]
fn a_bolt_without_a_locator_is_drawn_in_its_hole() {
    let drawn = |body: &str| {
        let d = design(body);
        let (g, mut b) = (build_graph(&d), OcctBackend::new());
        let plan = plan_assembly_export(&d, &g, &solve(&d, &g), &mut b).expect("a plan");
        let screw = plan.items.iter().find(|i| i.name.starts_with("ISO 4762"));
        let at = b
            .measure_bbox_tight(screw.expect("a screw").handle)
            .unwrap();
        [0.5 * (at.min[0] + at.max[0]), at.min[2], at.max[2]]
    };
    let near = |body: &str, want: [f64; 3]| {
        let found = drawn(body);
        let off = (0..3)
            .map(|k| (found[k] - want[k]).abs())
            .fold(0.0, f64::max);
        assert!(off < 1e-3, "{body}: {found:?}, not {want:?}");
    };
    // (The head of an M3 is 3 mm high.)
    near(
        &stack(TAPPED, 4.0, "cap_screw(M3, 10)", None),
        [8.0, -6.0, 7.0],
    );
    let two = |depths: [f64; 2]| {
        let [a, b] = [(8.0, depths[0]), (-8.0, depths[1])].map(|(x, z)| hole(x, [2.5, z, 1.0]));
        let lid = [8.0, -8.0].map(|x| hole(x, [3.4, -1.0, 5.0]));
        bolted(
            &plate([-20.0, 0.0], &[a, b]),
            &plate([0.0, 4.0], &lid),
            "cap_screw(M3, 10)",
            None,
        )
    };
    near(&two([-15.0, -15.0]), [-8.0, -6.0, 7.0]);
    near(&two([-15.0, -10.0]), [0.0, -6.0, 7.0]);
    // (Of square ones not all are measured, but that they differ is known of all.)
    let squares = |depths: [f64; 2]| {
        let [a, b] = [(8.0, depths[0]), (-8.0, depths[1])].map(|(x, z)| square(x, [2.5, z, 1.0]));
        let lid = [8.0, -8.0].map(|x| square(x, [3.2, -1.0, 6.0]));
        let base = plate([-20.0, 0.0], &[a, b]);
        bolted(&base, &plate([0.0, 5.0], &lid), M3X12, None)
    };
    near(&squares([-4.0, -10.0]), [0.0, -7.0, 8.0]);
    near(&squares([-10.0, -4.0]), [0.0, -7.0, 8.0]);
    near(&squares([-10.0, -10.0]), [-8.0, -7.0, 8.0]);
}

/// A box from `x` on, so long and `wide`, between two heights.
fn block([x, long]: [f64; 2], wide: f64, [from, to]: [f64; 2]) -> String {
    let (half, high) = (0.5 * wide, to - from);
    format!("move(box({long}mm, {wide}mm, {high}mm), {x}mm, -{half}mm, {from}mm)")
}

/// A square hole of this width at `x`.
fn square(x: f64, [wide, from, to]: [f64; 3]) -> String {
    block([x - 0.5 * wide, wide], wide, [from, to])
}

// Value: protects=a ledge on one side of the shank below the thread is in the way of the bolt; fails_when=only a floor
// all round the line is looked at, so a bolt cuts 3 mm into solid material and is ordered; why_new=found by reading;
// seam=the parts are hand geometry; no_claim=what of the lower part is over the bolt's head
#[test]
fn a_ledge_under_a_bolt_is_in_its_way() {
    // (4 mm of thread, and under that a wide pocket that ends so far behind the line of the hole at x.)
    let pocket = |x: f64, by: f64| block([x + by - 12.0, 12.0], 12.0, [-20.5, -4.0]);
    let thread = |x: f64| hole(x, [2.5, -4.0, 1.0]);
    let lid = |at: &[f64]| {
        let holes: Vec<String> = at.iter().map(|x| hole(*x, [3.2, -1.0, 6.0])).collect();
        plate([0.0, 5.0], &holes)
    };
    let with = |by: f64, bolt: &str, at: Option<f64>| {
        let base = plate([-20.0, 0.0], &[thread(8.0), pocket(8.0, by)]);
        bolted(&base, &lid(&[8.0]), bolt, at)
    };
    let blocked = OrderOutcome::Blocked;
    is(
        &with(0.45, M3X12, None),
        blocked,
        "meets a ledge in its hole in `base`",
    );
    is(
        &with(0.45, M3X12, None),
        blocked,
        "from under its head to that it is 9 mm",
    );
    is(&with(0.45, M3X12, Some(8.0)), blocked, "");
    // (An M3x8 ends over it, and one that only just touches the core is none.)
    is(
        &with(0.45, "cap_screw(M3, 8)", None),
        OrderOutcome::Ordered,
        "",
    );
    is(&with(1.15, M3X12, None), OrderOutcome::Ordered, "");
    let both = [thread(8.0), pocket(8.0, 0.45), hole(-8.0, TAPPED)];
    let both = bolted(&plate([-20.0, 0.0], &both), &lid(&[8.0, -8.0]), M3X12, None);
    is(&both, OrderOutcome::Indeterminate, "and not at another");
}

// Value: protects=holes are alike only if the nut is met alike at them; fails_when=of two holes only the one is judged
// that the bolt gets into the least, and the other one's nut is missed by 3 mm; why_new=found by reading; seam=the
// parts are hand geometry; no_claim=how the nut is held
#[test]
fn a_nut_is_met_at_every_hole_or_the_bolt_is_undecided() {
    let nut = format!("{M3X12}, hex_nut(M3)");
    // (Through 9 mm under a lid of 6 mm the tip ends 3 mm inside, or 3 mm under the bottom of a pocket.)
    let with = |pockets: &[f64]| {
        let mut base: Vec<String> = [8.0, -8.0].map(|x| square(x, [3.6, -10.0, 1.0])).to_vec();
        base.extend(pockets.iter().map(|x| square(*x, [7.0, -10.0, -3.0])));
        let lid = [8.0, -8.0].map(|x| square(x, [3.2, -1.0, 7.0]));
        bolted(
            &plate([-9.0, 0.0], &base),
            &plate([0.0, 6.0], &lid),
            &nut,
            None,
        )
    };
    for one in [8.0, -8.0] {
        is(
            &with(&[one]),
            OrderOutcome::Indeterminate,
            "and not at another",
        );
    }
    warns(&with(&[8.0, -8.0]), &[]);
    is(
        &with(&[]),
        OrderOutcome::Blocked,
        "nothing of it is in the nut",
    );
}

// Value: protects=one turn of thread is enough, in a hole that is no deeper either; fails_when=a hole counts from another
// depth on than a bolt holds; why_new=found by reading; seam=the parts are hand geometry; no_claim=threads that run out
#[test]
fn a_hole_of_one_turn_is_one() {
    for at in BOTH {
        let deep = |deep: f64| stack([2.5, -deep, 1.0], 11.45, M3X12, at);
        warns(&deep(0.65), &["only 0.55 mm in the thread in `base`"]);
        is(&deep(0.45), OrderOutcome::Blocked, "");
    }
}

// Value: protects=an insert that is stated holds its bolt whatever is under it in the hole; fails_when=the bare hole is
// asked first, and the narrower bore under the insert is not reached; why_new=found by reading; seam=the parts are hand
// geometry; no_claim=whether the insert fits
#[test]
fn an_insert_holds_in_a_stepped_hole() {
    for at in BOTH {
        let with = |thick: f64| {
            let bores = [[4.2, -5.0, 1.0], [2.5, -21.0, 1.0]].map(|bore| hole(8.0, bore));
            let lid = plate([0.0, thick], &[hole(8.0, [3.4, -1.0, thick + 1.0])]);
            let bolt = format!("{M3X12}, thread_insert(M3, 4mm)");
            bolted(&plate([-20.0, 0.0], &bores), &lid, &bolt, at)
        };
        warns(&with(9.0), &[]);
        warns(
            &with(11.0),
            &["only 1 mm in the insert", "take a length of 16 mm"],
        );
        is(
            &with(11.7),
            OrderOutcome::Blocked,
            "in the insert in `base`",
        );
    }
}

// Value: protects=a part over the head of a bolt without a locator is in its way; fails_when=the head is looked for on
// the stack's axis, and drawn in its hole 8 mm beside that; why_new=found by reading; seam=the parts are hand geometry;
// no_claim=several bolts
#[test]
fn a_cover_over_the_head_in_its_hole_is_in_the_way() {
    let (base, lid) = (
        plate([-20.0, 0.0], &[hole(8.0, TAPPED)]),
        plate([0.0, 4.0], &[hole(8.0, [3.4, -1.0, 5.0])]),
    );
    let covered = |two: &str, cover: &str| {
        let three = format!("let cover = {cover}; return assembly(base, lid, cover)");
        two.replace("return assembly(base, lid)", &three)
    };
    // (The head is from 4 to 7 mm high.)
    let under = |from: f64| {
        let two = bolted(&base, &lid, "cap_screw(M3, 10)", None);
        let cover = block([4.0, 16.0], 40.0, [from, from + 3.5]);
        covered(&two, &cover)
    };
    is(&under(4.5), OrderOutcome::Blocked, "`cover`");
    is(&under(7.5), OrderOutcome::Ordered, "");
    let after = ordered(&under(7.5))
        .hardware
        .iter()
        .map(|step| step.after)
        .collect::<Vec<_>>();
    assert_eq!(after, [2], "the bolt goes in before the cover");
    // (Of two holes that are alike the cover is over the one it is drawn in.)
    let both = [8.0, -8.0];
    let (base, lid) = (
        plate([-20.0, 0.0], &both.map(|x| hole(x, TAPPED))),
        plate([0.0, 4.0], &both.map(|x| hole(x, [3.4, -1.0, 5.0]))),
    );
    let cover = block([-20.0, 16.0], 40.0, [4.5, 8.0]);
    let two = bolted(&base, &lid, "cap_screw(M3, 10)", None);
    is(
        &covered(&two, &cover),
        OrderOutcome::Indeterminate,
        "at one of its holes",
    );
    // (No place for it is the other hole of the lid over a bore that is wider than the thread, or over none.)
    let clearance = hole(8.0, [4.5, -21.0, 1.0]);
    for others in [vec![], vec![clearance]] {
        let holes = [vec![hole(-8.0, TAPPED)], others].concat();
        let two = bolted(
            &plate([-20.0, 0.0], &holes),
            &lid,
            "cap_screw(M3, 10)",
            None,
        );
        is(
            &covered(&two, &cover),
            OrderOutcome::Blocked,
            "`cover` (part #2) is in the way of its tool",
        );
    }
}

// Value: protects=a part over the head at one hole says nothing where the bolt may be in another one; fails_when=the
// hole that is not measured, as the bolt gets farther into the nut there, is forgotten, or the head is looked for on the
// axis, where there is no hole; why_new=found by reading; seam=the parts are hand geometry; no_claim=that the bolt is
// refused where a cover is over all of its holes
#[test]
fn a_cover_over_one_of_two_holes_refuses_no_bolt() {
    let lid = plate(
        [0.0, 5.0],
        &[8.0, -8.0].map(|x| square(x, [3.2, -1.0, 6.0])),
    );
    let with = |base: &str, bolt: &str, cover: &str| {
        let two = bolted(base, &lid, bolt, None);
        let three = format!("let cover = {cover}; return assembly(base, lid, cover)");
        two.replace("return assembly(base, lid)", &three)
    };
    // (1 mm of the nut is on the bolt at x, and all of it on the other side, where the hole has a groove, too.)
    let nut = format!("{M3X12}, hex_nut(M3)");
    for x in [8.0, -8.0] {
        let mut holes = [x, -x].map(|x| square(x, [3.6, -7.0, 1.0])).to_vec();
        holes.push(square(-x, [7.0, -7.0, -4.0]));
        holes.push(square(-x, [7.0, -2.0, -1.0]));
        let base = plate([-6.0, 0.0], &holes);
        let over = |x: f64| block([1.5 * x - 8.0, 16.0], 40.0, [5.5, 9.0]);
        let covered = [x, -x].map(|x| ordered(&with(&base, &nut, &over(x))));
        for order in &covered {
            assert_ne!(order.outcome, OrderOutcome::Blocked, "{}", order.detail);
        }
        assert!(covered[0].detail.contains("at one of its holes"));
    }
    // (Two holes that differ, and a bar between them, 1.25 mm beside the room for the tool at each.)
    let deep = [
        square(8.0, [2.6, -8.0, 1.0]),
        square(-8.0, [2.6, -21.0, 1.0]),
    ];
    let between = block([-3.0, 6.0], 40.0, [5.5, 9.0]);
    is(
        &with(&plate([-20.0, 0.0], &deep), M3X12, &between),
        OrderOutcome::Ordered,
        "",
    );
}

// Value: protects=the length that is recommended holds, and is one that can be bought; fails_when=it is found by a
// subtraction, over a gap in the thread, where the floor is in the way, or at one hole of two; why_new=found by reading;
// seam=the parts are hand geometry; no_claim=sizes without a norm
#[test]
fn the_recommended_length_holds() {
    for at in BOTH {
        // (So long a thread, a gap down to 4 mm, and 5 mm of thread more.)
        let gap = |first: f64| {
            let bores = [[2.5, -9.0, 1.0], [4.0, -4.0, -first]].map(|bore| hole(8.0, bore));
            let lid = plate([0.0, 10.0], &[hole(8.0, [3.4, -1.0, 11.0])]);
            bolted(&plate([-20.0, 0.0], &bores), &lid, M3X12, at)
        };
        warns(
            &gap(1.0),
            &["only 1 mm in the thread", "take a length of 16 mm"],
        );
        // (An M3x16 is 2.3 mm in it, which is little; an M3x20 would stand on the floor.)
        if at.is_some() {
            is(&gap(0.3), OrderOutcome::Blocked, "take a length of 16 mm");
        }
        // (In 5 mm an M3x16 would stand on the floor.)
        let short = stack([2.5, -5.0, 1.0], 10.0, M3X12, at);
        warns(&short, &["only 2 mm in the thread", "no longer bolt helps"]);
        // (Nor in a bore so deep for an insert, whose walls are wider than the thread.)
        let insert = |deep: f64| {
            let bolt = format!("{M3X12}, thread_insert(M3, 4mm)");
            stack([4.2, -deep, 1.0], 10.0, &bolt, at)
        };
        let little = "only 2 mm in the insert";
        warns(&insert(5.0), &[little, "no longer bolt helps"]);
        warns(&insert(7.0), &[little, "take a length of 16 mm"]);
    }
    // (At x = -8 the head is 1 mm deeper, and the hole so deep.)
    let two = |deep: f64, hole: &dyn Fn(f64, [f64; 3]) -> String| {
        let base = [hole(8.0, TAPPED), hole(-8.0, [2.5, -deep, 1.0])];
        let lid = [
            hole(8.0, [3.4, -1.0, 11.0]),
            hole(-8.0, [3.4, -1.0, 11.0]),
            hole(-8.0, [7.0, 9.0, 11.0]),
        ];
        let [base, lid] = [plate([-20.0, 0.0], &base), plate([0.0, 10.0], &lid)];
        bolted(&base, &lid, M3X12, None)
    };
    for hole in [&hole as &dyn Fn(f64, [f64; 3]) -> String, &square] {
        warns(&two(4.0, hole), &["only 2 mm", "no longer bolt helps"]);
        warns(&two(15.0, hole), &["only 2 mm", "take a length of 16 mm"]);
    }
    is(
        &stack(TAPPED, 11.7, M3X12, None),
        OrderOutcome::Blocked,
        "take a length of 16 mm",
    );
}

// Value: protects=bolts are told in one line only if all of it is so of each; fails_when=two inserts of which the same
// length of bolt is held are one, and the warning for one of them is lost or told of both; why_new=found by reading;
// seam=the parts are hand geometry; no_claim=none
#[test]
fn bolts_with_other_inserts_are_told_apart() {
    let at = [8.0, -8.0];
    let base = plate([-20.0, 0.0], &at.map(|x| hole(x, [4.0, -12.0, 1.0])));
    let lid = plate([0.0, 10.0], &at.map(|x| hole(x, [3.4, -1.0, 11.0])));
    let with = |long: [f64; 2]| {
        let mut bolts = String::new();
        for (k, long) in long.into_iter().enumerate() {
            let at = format!(
                "Hole {{ d: 3mm }}, move(cylinder(3mm, 1mm, datum_z()), {}mm, 0mm, 0mm)",
                at[k]
            );
            bolts += &format!(
                "bolt(provide(base.h{k}, {at}), provide(lid.h{k}, {at}), {M3X12}, thread_insert(M3, {long}mm)); "
            );
        }
        format!("let base = {base}; let lid = {lid}; {bolts} return assembly(base, lid);")
    };
    let words = [
        "the bolt `M3x12`",
        "only 2 mm in the insert",
        "take a length of 16 mm",
    ];
    warns(&with([2.0, 5.7]), &words);
    warns(&with([5.7, 2.0]), &words);
    warns(&with([5.7, 5.7]), &["the 2 bolts `M3x12`"]);
}
