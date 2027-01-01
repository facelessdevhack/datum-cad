//! `gear_drive` on the finished parts of ring gears and helical gears.

use datum_core::discharge::Status;
use datum_core::gear_drive::meshing::Teeth;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;
use std::f64::consts::PI;

/// Two gears on pins of a plate, `distance` (mm) apart on X.
struct Pair {
    /// Each where it is drawn, with a tooth (in a ring gear a space) on its `+X`.
    gears: [String; 2],
    distance: f64,
    /// How far the second one is turned (deg).
    spin: f64,
    /// The range of the first pivot (deg).
    range: [f64; 2],
    /// The diameter (mm) of the hole in an outer gear.
    hole: f64,
    /// Whether collars below and bars above leave the gears, 4 mm wide, 0.1 mm of way either side.
    stops: bool,
}

impl Pair {
    fn new(first: &str, second: &str, distance: f64) -> Pair {
        Pair {
            gears: [first.into(), second.into()],
            distance,
            spin: 0.0,
            range: [-3.0, 3.0],
            hole: 5.6,
            stops: false,
        }
    }

    fn teeth(&self) -> Teeth {
        let d = self.distance;
        // (A ring gear has its hole.)
        let bored = |gear: &String| match gear.contains("ring_gear") {
            true => gear.clone(),
            false => format!("cut({gear}, hole)"),
        };
        let [a, b] = self.gears.each_ref().map(bored);
        let [lo, hi] = self.range;
        let stop = |x: f64| {
            format!(
                ", move(cylinder(8mm, 1.9mm, z), {x}mm, 0mm, -2mm), move(box(4mm, 3mm, 10mm), {}mm, 17mm, -4mm), \
                 move(box(4mm, 23mm, 2mm), {}mm, -3mm, 4.1mm)",
                x - 2.0,
                x - 2.0
            )
        };
        let stops = match self.stops {
            true => [stop(0.0), stop(d)].concat(),
            false => String::new(),
        };
        let source = format!(
            "struct Seat {{ d: Length }}\n\
             fn main() {{ process fdm; let z = datum_z();\n    \
             let pin_a = cylinder(5mm, 10mm, z); let pin_b = move(cylinder(5mm, 10mm, z), {d}mm, 0mm, 0mm);\n    \
             let plate = fuse(move(box(80mm, 40mm, 3mm), -20mm, -20mm, -4mm), move(cylinder(5mm, 12mm, z), 0mm, 0mm, -2mm), \
             move(cylinder(5mm, 12mm, z), {d}mm, 0mm, -2mm){stops});\n    \
             let hole = move(cylinder({}mm, 20mm, z), 0mm, 0mm, -5mm);\n    \
             let a = {a};\n    \
             let b = move(rotate({b}, 0, 0, 1, {}deg), {d}mm, 0mm, 0mm);\n    \
             pivot(provide(plate.a, Seat {{ d: 5mm }}, pin_a), provide(a.bore, Seat {{ d: 5.6mm }}, pin_a), {lo}deg, {hi}deg);\n    \
             pivot(provide(plate.b, Seat {{ d: 5mm }}, pin_b), provide(b.bore, Seat {{ d: 5.6mm }}, pin_b));\n    \
             gear_drive(a, b);\n    emit assembly(plate, a, b); }}\n",
            self.hole, self.spin
        );
        let result = compile(&source);
        assert!(result.accepted(), "{:#?}\n{source}", result.diagnostics);
        let design = result.design.expect("a design");
        let graph = datum_core::assembly::build_graph(&design);
        let report =
            datum_core::motion_check::check_motion(&design, &graph, &mut OcctBackend::new());
        let [teeth] = &report.teeth[..] else {
            panic!("one gear drive: {:?}", report.teeth);
        };
        assert!(
            teeth.status == Status::Pass || report.status() != Status::Pass,
            "the report passes over: {}",
            teeth.detail
        );
        if teeth.status == Status::Pass {
            assert_eq!(report.status(), Status::Pass, "{report:#?}");
        }
        teeth.clone()
    }

    fn passes(&self) -> f64 {
        let teeth = self.teeth();
        assert_eq!(teeth.status, Status::Pass, "{}", teeth.detail);
        teeth.contact_ratio.expect("a contact ratio")
    }

    /// It passes: how far (mm) it says that the driven gear lags where the edges of the tips push on (0: nothing is said).
    fn lag(&self) -> f64 {
        let teeth = self.teeth();
        assert_eq!(teeth.status, Status::Pass, "{}", teeth.detail);
        let told = teeth.detail.split("the driven gear lags up to ").nth(1);
        told.map_or(0.0, |t| {
            t.split("mm").next().expect("mm").parse().expect("a number")
        })
    }

    fn fails(&self, says: &[&str]) {
        let teeth = self.teeth();
        assert_eq!(teeth.status, Status::Fail, "{}", teeth.detail);
        for word in says {
            assert!(
                teeth.detail.contains(word),
                "{word:?} is not in: {}",
                teeth.detail
            );
        }
    }
}

const RING: &str = "ring_gear(1mm, 60, 20deg, 4mm, 70mm)";
const PLANET: &str = "spur_gear(1mm, 24, 20deg, 4mm)";

/// The contact ratio of 24 teeth of module 1 at 20 degrees in 60 with the ring's tips at `tip` (mm): the tangent form.
fn in_the_ring(tip: f64, distance: f64) -> f64 {
    let tan = |z: f64, r: f64| (0.5 * z * 20f64.to_radians().cos() / r).acos().tan();
    let working = (18.0 * 20f64.to_radians().cos() / distance).acos().tan();
    (24.0 * (tan(24.0, 13.0) - working) - 60.0 * (tan(60.0, tip) - working)) / (2.0 * PI)
}

// Value: protects=a ring gear and its planet are read off the finished parts, whichever is named first; fails_when=the
// flanks of a ring are looked for on the wrong side or at the wrong place; why_new=ring gears are new; seam=Flanks::of
#[test]
fn a_whole_ring_gear_holds_its_planet_as_the_book_has_it() {
    let want = in_the_ring(29.0, 17.9);
    for pair in [Pair::new(RING, PLANET, 17.9), Pair::new(PLANET, RING, 17.9)] {
        let got = pair.passes();
        assert!((got - want).abs() < 0.01, "{got}, by the book {want}");
    }
}

/// A hole of 3 mm through the teeth of the ring round `angle` (deg).
fn drilled(angle: f64) -> String {
    format!(
        "cut({RING}, rotate(move(cylinder(3mm, 8mm, z), 30mm, 0mm, -2mm), 0, 0, 1, {angle}deg))"
    )
}

#[test]
fn a_tooth_that_a_ring_gear_lacks_is_refused_where_it_is_needed() {
    // The tooth between the space on +X and the next one, 6 degrees on.
    Pair::new(&drilled(3.0), PLANET, 17.9).fails(&[
        "the tooth of the first gear at 3.00°",
        // (The hole ends 1.5 mm outside the pitch circle, before the root.)
        "its drawn flank is there from 30.9",
    ]);
    Pair::new(&drilled(-3.0), PLANET, 17.9).fails(&["the tooth of the first gear at 357.00°"]);
    Pair::new(&drilled(93.0), PLANET, 17.9).passes();
}

/// The ring with its tips turned out to the radius `tip` (mm).
fn turned_out(tip: f64) -> String {
    format!(
        "cut({RING}, move(cylinder({}mm, 8mm, z), 0mm, 0mm, -2mm))",
        2.0 * tip
    )
}

#[test]
fn tips_that_are_turned_out_of_a_ring_pass_while_the_teeth_hold() {
    // Where the book has 1.02 and 0.98 (with the axes 0.004 mm closer the ratio is 0.003 less).
    let tip = |ratio: f64| {
        let (mut lo, mut hi) = (29.0, 31.0);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if in_the_ring(mid, 17.9) > ratio {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    };
    let got = Pair::new(&turned_out(tip(1.02)), PLANET, 17.9).passes();
    assert!((got - 1.02).abs() < 0.005, "{got}");
    // Below 1 the edges of the tips push on. `lag.py` (outlines, by trying, the axes 0.004 mm closer): 0.0058 mm with tips at
    // 30.2 mm, 0.0138 at 30.5 mm, 0.052 at 30.7 mm.
    let of = |tip: f64| Pair::new(&turned_out(tip), PLANET, 17.9);
    assert_eq!(of(tip(1.02)).lag(), 0.0);
    for (tip, want) in [(tip(0.98), 0.0005), (30.2, 0.0058), (30.5, 0.0138)] {
        let lag = of(tip).lag();
        assert!(
            lag > 0.0 && (lag - want).abs() < 0.0015,
            "{tip}: {lag}, not {want}"
        );
    }
    of(30.7).fails(&["let go of each other"]);
}

/// 24 and 18 teeth of module 1 at 20 degrees, 4 mm wide, a gap of the second one on the first tooth of the first one.
fn helical(first: &str, second: &str) -> Pair {
    let mut pair = Pair::new(first, second, 21.1);
    pair.spin = 180.0 + 10.0;
    pair
}

const RIGHT: &str = "helical_gear(1mm, 24, 20deg, 4mm, 20deg)";
const LEFT: &str = "helical_gear(1mm, 18, 20deg, 4mm, -20deg)";

/// Their contact ratio with the tips of the first gear at `tip` (mm): the tangent form, and what the teeth lean over by
/// their width, in pitches.
fn leaning(tip: f64) -> f64 {
    let tan = |z: f64, r: f64| (0.5 * z * 20f64.to_radians().cos() / r).acos().tan();
    let working = (21.0 * 20f64.to_radians().cos() / 21.1).acos().tan();
    (24.0 * (tan(24.0, tip) - working) + 18.0 * (tan(18.0, 10.0) - working)) / (2.0 * PI)
        + 4.0 * 20f64.to_radians().tan() / PI
}

// Value: protects=helical teeth are read off the finished parts and touch at another height at another time; fails_when=
// the flats between two copies of the outline are taken for missing teeth, or the lean is left out; why_new=helical gears
// are new; seam=Flanks::of
#[test]
fn whole_helical_gears_hold_each_other_as_the_book_has_it() {
    let got = helical(RIGHT, LEFT).passes();
    assert!(
        (got - leaning(13.0)).abs() < 0.015,
        "{got}, by the book {}",
        leaning(13.0)
    );
}

#[test]
fn helical_tips_that_are_turned_down_pass_while_the_teeth_hold() {
    let turned = |r: f64| {
        format!(
            "intersect({RIGHT}, move(cylinder({}mm, 8mm, z), 0mm, 0mm, -2mm))",
            2.0 * r
        )
    };
    let got = helical(&turned(12.6), LEFT).passes();
    assert!(
        (got - leaning(12.6)).abs() < 0.015,
        "{got}, by the book {}",
        leaning(12.6)
    );
    // Lower the edges push on: `helix.py` (the lag of a section by trying, over the heights of 1 of the 4 mm) has 0.0122 mm at
    // 11.7 mm and 0.07 mm at 11.5 mm. (Some flats more in the kernel.)
    let lag = helical(&turned(11.7), LEFT).lag();
    assert!((lag - 0.0122).abs() < 0.0015, "{lag}");
    helical(&turned(11.5), LEFT).fails(&["let go of each other", "first gear"]);
}

#[test]
fn a_tooth_that_a_helical_gear_lacks_is_refused_where_it_is_needed() {
    // Out of the tooth on +X, which leans over by 1.5 mm on its way up, and out of the one across.
    let drilled =
        |x: f64, y: f64| format!("cut({RIGHT}, move(cylinder(4mm, 8mm, z), {x}mm, {y}mm, -2mm))");
    helical(&drilled(12.0, 0.7), LEFT).fails(&["the tooth of the first gear at 0.00°"]);
    let mut across = helical(&drilled(-12.0, -0.7), LEFT);
    // (How far a helical gear slides is how far it turns: without stops nobody knows whether it gets to the gap.)
    let open = across.teeth();
    assert_eq!(open.status, Status::Indeterminate, "{}", open.detail);
    assert!(open.detail.contains("not shown how far"), "{}", open.detail);
    across.stops = true;
    across.passes();
}

// Value: protects=a wide gear with many teeth, which is up to 0.15 mm thinner between the copies of its outline than its
// numbers, lacks no tooth and promises no more than it has; fails_when=its flats are read as missing flanks, or the play
// is said to be that of the numbers; why_new=new; seam=GearTeeth::section
#[test]
fn a_large_helical_gear_is_whole_and_says_the_play_it_is_built_with() {
    let mut pair = Pair::new(
        "helical_gear(2mm, 100, 20deg, 20mm, 20deg)",
        "helical_gear(2mm, 20, 20deg, 20mm, -20deg)",
        120.1,
    );
    pair.spin = 180.0 + 9.0;
    pair.range = [-0.5, 0.5];
    let teeth = pair.teeth();
    assert_eq!(teeth.status, Status::Pass, "{}", teeth.detail);
    // 2 a (inv a' - inv a) with cos a' = 120 cos 20 / 120.1.
    assert!(
        teeth.detail.contains("play 0.073mm to 0."),
        "{}",
        teeth.detail
    );
}

#[test]
fn a_helical_planet_holds_in_a_helical_ring_of_its_hand() {
    let ring = "ring_gear(1mm, 60, 20deg, 4mm, 70mm, 20deg)";
    let planet = "helical_gear(1mm, 24, 20deg, 4mm, 20deg)";
    let want = in_the_ring(29.0, 17.9) + 4.0 * 20f64.to_radians().tan() / PI;
    for (first, second) in [(ring, planet), (planet, ring)] {
        let got = Pair::new(first, second, 17.9).passes();
        assert!((got - want).abs() < 0.02, "{got}, by the book {want}");
    }
}

#[test]
fn a_ring_gear_with_too_few_teeth_more_than_its_planet_is_refused_with_the_number() {
    let ring = "ring_gear(1mm, 40, 20deg, 4mm, 50mm)";
    let planet = "spur_gear(1mm, 33, 20deg, 4mm, 0.05mm)";
    let mut pair = Pair::new(ring, planet, 3.5);
    pair.range = [-1.0, 1.0];
    pair.fails(&["9 teeth more", "31 teeth on the second gear"]);
}

/// 32 teeth thinned by 0.1 mm in a ring of 40, 4 mm apart, the tips turned down to 16.9 mm but for one tooth at `kept` (deg).
fn in_forty(kept: Option<f64>) -> Pair {
    let inside = "move(cylinder(33.8mm, 8mm, z), 0mm, 0mm, -2mm)";
    let left = kept.map_or(inside.to_string(), |angle| {
        format!("fuse({inside}, rotate(move(box(6mm, 3mm, 8mm), 14mm, -1.5mm, -2mm), 0, 0, 1, {angle}deg))")
    });
    let off = format!("cut(move(cylinder(40mm, 8mm, z), 0mm, 0mm, -2mm), {left})");
    let planet = format!("cut(spur_gear(1mm, 32, 20deg, 4mm, 0.1mm), {off})");
    let mut pair = Pair::new(&planet, "ring_gear(1mm, 40, 20deg, 4mm, 50mm)", 4.0);
    pair.range = [-6.0, 6.0];
    // (Room for the pin of the ring, too.)
    pair.hole = 14.0;
    pair
}

// Value: protects=a tip that comes on the end of a tooth is found on the finished part, on the teeth that come there; fails_when=
// the drawn tips are asked, or those beside the line between the axes only; why_new=new; seam=MotionReport::teeth
// Expected: exact involutes outside of datum: a tip at 17 mm meets the end of a ring's tooth 6.257 pitches of 11.25 degrees
// (70.4) beside where the gears touch, on either side of it, and at 16.9 mm none does. They touch at 180 degrees.
#[test]
fn a_tip_that_comes_on_the_end_of_a_ring_s_tooth_is_refused() {
    in_forty(None).passes();
    in_forty(Some(0.0)).passes();
    for side in [180.0 - 67.5, 180.0 + 67.5] {
        in_forty(Some(side)).fails(&["end on", "9 teeth more"]);
    }
}

// Value: protects=a helical gear that was faced down is as large as what is left of it; fails_when=the flats between the copies of
// its whole blank are taken off; why_new=found by a second reader; seam=Flanks::of
// Expected by hand: 8.8 mm at 15 degrees are two flats of 0.118 rad; the lowest 0.4 mm of them are 0.99943 as large as the outline
// and hold with tips at 10.619 mm (ratio 1.0 at 10.612 mm), the middle of the first flat is 0.9983 as large (10.600 mm).
#[test]
fn helical_gears_that_are_faced_down_hold_with_what_is_left() {
    let gear = |hand: &str| {
        format!(
            "intersect(helical_gear(1mm, 20, 20deg, 8.8mm, {hand}15deg, 0.03mm), move(cylinder(21.238mm, 1mm, z), 0mm, 0mm, -0.6mm))"
        )
    };
    let mut pair = Pair::new(&gear(""), &gear("-"), 20.02);
    pair.spin = 180.0 + 9.0;
    // (More than a pitch of 18 degrees.)
    pair.range = [-10.0, 10.0];
    pair.passes();
}
