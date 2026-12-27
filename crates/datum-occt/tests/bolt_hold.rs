//! What holds a bolt, and whether there is a place for it at all: against hand geometry of an M3 cap screw
//! (head 5.5 mm, core 2.375 mm, pitch 0.5 mm) through a lid from z = 0 up into a base below it.

mod common;

use common::bolts::ordered;
use datum_core::insertion::OrderOutcome;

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
        let shallow =
            "less than one turn (0.5 mm). It is 12 mm long, and has to be 14.9 mm long at least";
        is(&lid(11.9), OrderOutcome::Blocked, shallow);
        is(&lid(11.501), OrderOutcome::Blocked, "less than one turn");
        warns(
            &lid(11.5),
            &[
                "only 0.5 mm in the thread in `base`",
                "14.5 mm long at least",
            ],
        );
        warns(
            &lid(9.1),
            &[
                "only 2.9 mm in the thread",
                "`lid`",
                "12.1 mm long at least",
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
}
