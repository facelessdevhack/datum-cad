//! `gear_drive` on the finished parts: gears whose teeth were turned down, cut or taken away.

use datum_core::discharge::Status;
use datum_core::gear_drive::meshing::Teeth;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;
use std::f64::consts::PI;

/// Two gears of module 1, 20 degrees, 4 mm wide, on pins of a plate, the second one with a gap on the first one.
struct Pair {
    teeth: [u32; 2],
    distance: f64,
    /// What is done to each gear where it is drawn: `t` is the gear, with its first tooth on +X.
    then: [String; 2],
    /// The range of the first pivot (deg).
    range: Option<[f64; 2]>,
}

impl Pair {
    fn new(teeth: [u32; 2], distance: f64) -> Pair {
        Pair {
            teeth,
            distance,
            then: ["return t;".into(), "return t;".into()],
            range: Some([-3.0, 3.0]),
        }
    }

    fn over(mut self, lo: f64, hi: f64) -> Pair {
        self.range = Some([lo, hi]);
        self
    }

    fn with(mut self, side: usize, then: &str) -> Pair {
        self.then[side] = then.into();
        self
    }

    /// A tooth of the first gear lies on the line between the axes, a gap of the second one across from it.
    fn source(&self) -> String {
        let [a, b] = self.teeth;
        let d = self.distance;
        let spin = 180.0
            + if b % 2 == 0 {
                180.0 / f64::from(b)
            } else {
                0.0
            };
        let range = (self.range).map_or(String::new(), |[lo, hi]| format!(", {lo}deg, {hi}deg"));
        format!(
            "struct Seat {{ d: Length }}\n\
             fn ring(outer: Length, inner: Length) -> Solid {{ let z = datum_z();\n    \
             return move(cut(cylinder(outer, 8mm, z), cylinder(inner, 8mm, z)), 0mm, 0mm, -2mm); }}\n\
             fn first() -> Solid {{ let t = spur_gear(1mm, {a}, 20deg, 4mm); {} }}\n\
             fn second() -> Solid {{ let t = spur_gear(1mm, {b}, 20deg, 4mm); {} }}\n\
             fn main() {{ process fdm; let z = datum_z();\n    \
             let pin_a = cylinder(5mm, 10mm, z); let pin_b = move(cylinder(5mm, 10mm, z), {d}mm, 0mm, 0mm);\n    \
             let plate = fuse(move(box(80mm, 40mm, 3mm), -20mm, -20mm, -4mm), move(cylinder(5mm, 12mm, z), 0mm, 0mm, -2mm), \
             move(cylinder(5mm, 12mm, z), {d}mm, 0mm, -2mm));\n    \
             let a = cut(first(), move(cylinder(5.6mm, 20mm, z), 0mm, 0mm, -5mm));\n    \
             let b = move(rotate(cut(second(), move(cylinder(5.6mm, 20mm, z), 0mm, 0mm, -5mm)), 0, 0, 1, {spin}deg), {d}mm, 0mm, 0mm);\n    \
             pivot(provide(plate.a, Seat {{ d: 5mm }}, pin_a), provide(a.bore, Seat {{ d: 5.6mm }}, pin_a){range});\n    \
             pivot(provide(plate.b, Seat {{ d: 5mm }}, pin_b), provide(b.bore, Seat {{ d: 5.6mm }}, pin_b));\n    \
             gear_drive(a, b);\n    emit assembly(plate, a, b); }}\n",
            self.then[0], self.then[1]
        )
    }

    fn teeth(&self) -> Teeth {
        teeth_of(&self.source())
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

    fn fails(&self, says: &[&str]) -> String {
        let teeth = self.teeth();
        assert_eq!(teeth.status, Status::Fail, "{}", teeth.detail);
        for word in says {
            assert!(
                teeth.detail.contains(word),
                "{word:?} is not in: {}",
                teeth.detail
            );
        }
        teeth.detail
    }
}

fn teeth_of(source: &str) -> Teeth {
    let result = compile(source);
    assert!(result.accepted(), "{:#?}\n{source}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = datum_core::assembly::build_graph(&design);
    let report = datum_core::motion_check::check_motion(&design, &graph, &mut OcctBackend::new());
    let [teeth] = &report.teeth[..] else {
        panic!("one gear drive: {:?}", report.teeth);
    };
    assert!(
        teeth.status == Status::Pass || report.status() != Status::Pass,
        "the report passes over: {}",
        teeth.detail
    );
    teeth.clone()
}

/// The contact ratio of two gears of module 1, 20 degrees, with tips at `tip`: Shigley's tangent form.
fn by_the_book(teeth: [f64; 2], tip: [f64; 2], distance: f64) -> f64 {
    let base = teeth.map(|z| 0.5 * z * 20f64.to_radians().cos());
    let working = ((base[0] + base[1]) / distance).acos().tan();
    (0..2)
        .map(|k| teeth[k] / (2.0 * PI) * ((base[k] / tip[k]).acos().tan() - working))
        .sum()
}

#[test]
fn whole_gears_hold_each_other_as_the_book_has_it() {
    for (teeth, distance) in [([20, 20], 20.1), ([24, 18], 21.1), ([15, 32], 23.55)] {
        let want = by_the_book(
            teeth.map(f64::from),
            teeth.map(|z| f64::from(z) / 2.0 + 1.0),
            distance,
        );
        let got = Pair::new(teeth, distance).passes();
        assert!(
            (got - want).abs() < 0.01,
            "{teeth:?}: {got}, by the book {want}"
        );
    }
}

/// Two gears of 20 teeth 20.1 mm apart (tips at 11 mm).
const PLAIN: ([u32; 2], f64) = ([20, 20], 20.1);

/// Where the tips of one of them have to be for the contact ratio `ratio`, with the axes `off` farther apart.
fn tip_for(ratio: f64, off: f64) -> f64 {
    let (mut lo, mut hi) = (9.5, 11.0);
    for _ in 0..60 {
        let r = 0.5 * (lo + hi);
        match by_the_book([20.0; 2], [r, 11.0], PLAIN.1 + off) < ratio {
            true => lo = r,
            false => hi = r,
        }
    }
    hi
}

/// All tips turned down to the radius `r`.
fn turned_down(r: f64) -> String {
    format!("return cut(t, ring(40mm, {}mm));", 2.0 * r)
}

/// The tooth at `angle` (deg) turned down to the radius `r`.
fn tooth_down(angle: f64, r: f64) -> String {
    format!(
        "return cut(t, rotate(intersect(ring(40mm, {}mm), move(box(9mm, 3mm, 8mm), 6mm, -1.5mm, -2mm)), 0, 0, 1, {angle}deg));",
        2.0 * r
    )
}

// Value: protects=tips turned down on purpose pass as long as the real teeth hold each other, with their edges up to a lag of
// 0.02 modules, and no further; fails_when=the drawn tips are asked, or a turned tip is refused as such; why_new=the contact
// ratio was that of the drawn gears; seam=MotionReport::teeth
// Expected: the book for a ratio of 1; `lag.py` (outlines, by trying) for the lag, with the axes 0.004 mm farther: 0.0102 mm
// with tips at 10.1 mm, 0.0182 at 10.01, 0.022 at 9.975. In the kernel (`kernel_lag.py`) within 0.0007 mm of it.
#[test]
fn turned_down_tips_pass_while_the_teeth_hold_and_not_below() {
    let distance = PLAIN.1;
    // (The way of one tooth, so that the place where they let go is on it.)
    let of = || Pair::new(PLAIN.0, distance).over(-9.0, 9.0);
    for side in [0, 1] {
        let got = of().with(side, &turned_down(10.6)).passes();
        let want = by_the_book([20.0; 2], [10.6, 11.0], distance);
        assert!((got - want).abs() < 0.01, "{got}, by the book {want}");
        // A pivot may stand 0.004 mm beside the axis of its gear: that alone asks for tips 0.0046 mm higher.
        let least = tip_for(1.0, 0.004);
        assert_eq!(of().with(side, &turned_down(least + 0.002)).lag(), 0.0);
        assert_eq!(of().with(side, &turned_down(least - 0.002)).lag(), 0.001);
        let low = of().with(side, &turned_down(10.1)).lag();
        assert!((low - 0.0102).abs() < 0.001, "{low}");
        of().with(side, &turned_down(10.01)).passes();
        of().with(side, &turned_down(9.975))
            .fails(&["let go of each other", "at most 0.020mm"]);
    }
}

#[test]
fn a_gear_without_its_teeth_turns_nothing() {
    // The probe `toothless.datum`: turned down to the root.
    let why = Pair::new([24, 18], 21.1)
        .with(1, &turned_down(7.7))
        .fails(&["second gear", "its flank is not there"]);
    assert!(!why.contains("the first gear at"), "{why}");
}

#[test]
fn a_missing_tooth_is_refused_where_it_is_needed_and_nowhere_else() {
    let gone = |angle: f64| {
        format!(
        "return cut(t, rotate(move(box(9mm, 2.8mm, 8mm), 8.8mm, -1.4mm, -2mm), 0, 0, 1, {angle}deg));"
    )
    };
    let of = |angle: f64| Pair::new(PLAIN.0, PLAIN.1).with(0, &gone(angle));
    of(0.0).fails(&["the tooth of the first gear at 0.00°"]);
    // Half round it is not needed on the way of 6 deg. Its neighbour holds until it is 0.52 of a pitch from the line
    // between the axes (half a contact ratio less a quarter, see the sector gear): that is at 170.6 deg.
    of(180.0).passes();
    of(180.0).over(0.0, 169.5).passes();
    of(180.0)
        .over(0.0, 172.0)
        .fails(&["the tooth of the first gear at 180.00°"]);
    // Nothing bounds the way.
    let mut free = of(180.0);
    free.range = None;
    free.fails(&[
        "the tooth of the first gear at 180.00°",
        "No pivot of the train has a range",
    ]);
}

// Value: protects=a sector gear passes over the way that its teeth cover and not past it, to 0.1 of a tooth;
// fails_when=every tooth is asked for, or none; why_new=new; seam=MotionReport::teeth
#[test]
fn a_sector_gear_holds_as_far_as_its_teeth_go() {
    // The second gear keeps the teeth 0.5, 1.5 and 2.5 pitches to either side of the line between the axes. The last one
    // is pushed by the first gear's tooth 2 pitches back, or from behind by the one 3 pitches back. A tooth lets go
    // `half` a contact ratio past the pitch point, the flank being a quarter pitch before or behind its middle: the
    // first pair at 2 + half + 0.25 pitches, the other one later at 3 + half - 0.25.
    let half = 0.5 * by_the_book([20.0; 2], [11.0; 2], PLAIN.1);
    let end = (2.25 + half) * 18.0;
    assert!((end - 53.6).abs() < 0.2, "{end}");
    // Drawn from -54° to 36° about its first tooth, which lies at -0.5: teeth -2..=3 stay.
    let keep = "let gone = [rotate(move(box(9mm, 2.8mm, 8mm), 8.8mm, -1.4mm, -2mm), 0, 0, 1, (k * 18 + 54) * 1deg) \
                for k in 0..14]; return cut(t, fuse(move(cylinder(1mm, 8mm, datum_z()), 0mm, 0mm, -2mm), ..gone));";
    let of = |to: f64| Pair::new(PLAIN.0, PLAIN.1).with(1, keep).over(-to, to);
    of(end - 1.0).passes();
    of(end + 1.0).fails(&["the tooth of the second gear"]);
    // To the last hundredth of a pitch: the flank of the first gear's tooth 2 pitches back runs along the line of
    // contact from its own tip to that of the other tooth. It touches with its back there: whichever of the two gears stands
    // as the range says, the first one is not ahead of it then.
    let base = 10.0 * 20f64.to_radians().cos();
    let (angle, working) = (20f64.to_radians(), (2.0 * base / PLAIN.1).acos());
    let to_base = PI / 40.0 + angle.tan() - angle;
    let line = PLAIN.1 * working.sin();
    let last = to_base + working - (line - (121.0 - base * base).sqrt()) / base;
    let exact = 36.0 + last.to_degrees();
    assert!((exact - end).abs() < 0.5, "{exact}");
    // (A pivot 0.004 mm beside its axis takes 0.04 deg more.)
    of(exact - 0.1).passes();
    of(exact + 0.01).fails(&["the tooth of the second gear"]);
}

// Value: protects=the stretches of the pairs have to meet, not their average; fails_when=the ratio of the finished gears
// is all that is asked; why_new=new; seam=GearDrive::hold
// Expected: the pairs by hand; the lags by `lag.py`: 0.0044 mm with 0.3 of a pitch off both, 0.0305 mm with tips at 10.4 mm.
#[test]
fn a_tooth_turned_down_on_each_gear_leaves_a_gap_that_no_average_shows() {
    // Each loses 0.3 of a pitch at its tip: alone 1.16 pairs are left there. The first gear's tooth 0 pushes a tooth
    // half a pitch ahead of it; when it lets go, 0.3 too early, the next pair has to be there: the first gear's tooth
    // behind it and the second one's half a pitch back (which is its tooth 0), 0.3 too late.
    let short = tip_for(by_the_book([20.0; 2], [11.0; 2], PLAIN.1) - 0.3, 0.0);
    let both = |short: f64, own: Option<f64>, other: Option<f64>| {
        let mut pair = Pair::new(PLAIN.0, PLAIN.1).over(-9.0, 9.0);
        for (side, angle) in [(0, own), (1, other)] {
            if let Some(angle) = angle {
                pair = pair.with(side, &tooth_down(angle, short));
            }
        }
        pair
    };
    let of = |own, other| both(short, own, other);
    let lags = |pair: Pair| {
        let lag = pair.lag();
        assert!((lag - 0.0044).abs() < 0.001, "{lag}");
    };
    assert_eq!(of(Some(0.0), None).lag(), 0.0);
    assert_eq!(of(None, Some(0.0)).lag(), 0.0);
    lags(of(Some(0.0), Some(0.0)));
    // A little lower the edges do not bridge it any more, though either gear alone needs none.
    assert_eq!(both(10.4, Some(0.0), None).lag(), 0.0);
    assert_eq!(both(10.4, None, Some(0.0)).lag(), 0.0);
    let why = both(10.4, Some(0.0), Some(0.0)).fails(&["over 0.4"]);
    assert!(
        why.contains("the tooth of the first gear at 0.00°"),
        "{why}"
    );
    // On the other flank it is the second gear's tooth ahead (one before its tooth 0), and never the one after that.
    lags(of(Some(0.0), Some(-18.0)));
    assert_eq!(of(Some(0.0), Some(-36.0)).lag(), 0.0);
    // The second gear upside down: its teeth count the other way round.
    let over = |angle: f64| {
        let down = tooth_down(angle, short).replace("return ", "let cut_down = ");
        let turned =
            format!("{down} return move(rotate(cut_down, 1, 0, 0, 180deg), 0mm, 0mm, 4mm);");
        of(Some(0.0), None).with(1, &turned)
    };
    lags(over(18.0));
    assert_eq!(over(-18.0).lag(), 0.0);
}

// Value: protects=each flank of a tooth is asked for on its own side, also of a gear that lies upside down; fails_when=the
// two flanks of the second gear change places; why_new=a tooth turned down loses both alike; seam=GearDrive::hold
#[test]
fn a_flank_counts_on_the_side_where_it_is_pushed() {
    // As above: the first gear's tooth 0 lets go too early, and the next one below it finds the second gear's tooth 0,
    // half a pitch below the line, from below. That tooth points to -X, so its own +Y side looks down.
    let short = tip_for(by_the_book([20.0; 2], [11.0; 2], PLAIN.1) - 0.3, 0.0);
    let halved = |y: f64, over: bool| {
        let cut = format!(
            "cut(t, intersect(ring(40mm, {}mm), move(box(9mm, 1.5mm, 8mm), 6mm, {y}mm, -2mm)))",
            2.0 * short
        );
        let second = match over {
            false => format!("return {cut};"),
            // (About X: the tooth stays, its sides change places.)
            true => format!("return move(rotate({cut}, 1, 0, 0, 180deg), 0mm, 0mm, 4mm);"),
        };
        Pair::new(PLAIN.0, PLAIN.1)
            .over(-9.0, 9.0)
            .with(0, &tooth_down(0.0, short))
            .with(1, &second)
    };
    let (above, below) = (0.0, -1.5);
    // (Where both let go the edges push on, with 0.0044 mm of lag as above.)
    assert!(halved(above, false).lag() > 0.003);
    assert_eq!(halved(below, false).lag(), 0.0);
    assert!(halved(below, true).lag() > 0.003);
    assert_eq!(halved(above, true).lag(), 0.0);
}

#[test]
fn a_bore_through_a_tooth_leaves_enough_of_its_width_or_not() {
    // Across the tooth at the pitch circle, in the middle of its 4 mm: 1 mm (the module) has to stay.
    let bored = |d: f64| {
        format!(
        "return cut(t, move(rotate(cylinder({d}mm, 6mm, datum_z()), 1, 0, 0, 90deg), 10mm, 3mm, 2mm));"
    )
    };
    Pair::new(PLAIN.0, PLAIN.1).with(0, &bored(2.4)).passes();
    Pair::new(PLAIN.0, PLAIN.1)
        .with(0, &bored(3.4))
        .fails(&["the tooth of the first gear at 0.00°"]);
}

#[test]
fn chamfered_and_thinned_teeth_hold_like_whole_ones() {
    // A chamfer of 0.5 mm on both ends of the teeth: 3 of 4 mm are left at the tip.
    let chamfered = "return intersect(t, fuse(move(cone(24mm, 20mm, 2mm, datum_z()), 0mm, 0mm, 2mm), \
                     move(rotate(cone(24mm, 20mm, 2mm, datum_z()), 1, 0, 0, 180deg), 0mm, 0mm, 2mm)));";
    let whole = by_the_book([20.0; 2], [11.0; 2], PLAIN.1);
    let got = Pair::new(PLAIN.0, PLAIN.1).with(0, chamfered).passes();
    assert!((got - whole).abs() < 0.01, "{got} {whole}");
    let thinned = "return spur_gear(1mm, 20, 20deg, 4mm, 0.2mm);";
    let got = Pair::new(PLAIN.0, 20.0).with(0, thinned).passes();
    let want = by_the_book([20.0; 2], [11.0; 2], 20.0);
    assert!((got - want).abs() < 0.01, "{got} {want}");
}

// Value: protects=teeth on a rim that has come off its hub turn nothing; fails_when=only the flanks are looked at;
// why_new=new; seam=MotionReport::teeth
#[test]
fn teeth_on_a_rim_that_is_cut_off_its_hub_are_no_pass() {
    let loose = "return cut(t, ring(15mm, 12mm));";
    let teeth = Pair::new(PLAIN.0, PLAIN.1).with(1, loose).teeth();
    assert_eq!(teeth.status, Status::Indeterminate, "{}", teeth.detail);
    assert!(
        teeth.detail.contains("second gear") && teeth.detail.contains("2 pieces"),
        "{}",
        teeth.detail
    );
}

/// Two gears of 20 teeth whose tips at 11 mm stand 0.05 mm in the roots of the other one, and at 10.85 mm 0.10 mm before them.
fn close() -> Pair {
    let mut pair = Pair::new([20, 20], 19.7);
    for then in &mut pair.then {
        *then = format!("let t = {THINNED}; return cut(t, ring(40mm, 21.7mm));");
    }
    pair
}

const THINNED: &str = "spur_gear(1mm, 20, 20deg, 4mm, 0.2mm)";

/// A gear of [`close`] whose tooth at `angle` (deg) still has what of its tip lies in `kept`, where that tooth is on `+X`.
fn keeping(kept: &str, angle: f64) -> String {
    format!(
        "let t = {THINNED}; return cut(t, cut(ring(40mm, 21.7mm), rotate({kept}, 0, 0, 1, {angle}deg)));"
    )
}

// Value: protects=whatever is left standing on a tooth counts, also where no flank is left beside it, and only where it comes
// into the other gear; fails_when=the tips are read off the flanks, or are one number for the whole wheel; why_new=found by a
// second reader; seam=MotionReport::teeth
// Expected by hand: roots at 8.75 mm. 19.7 - 8.75 - 11 = -0.05 mm, and with tips at 10.85 mm +0.10 mm.
#[test]
fn a_tip_counts_where_material_is_and_comes_into_the_other_gear() {
    let rib = "move(box(9mm, 0.22mm, 8mm), 6mm, -0.11mm, -2mm)";
    let tooth = "move(box(9mm, 3mm, 8mm), 6mm, -1.5mm, -2mm)";
    close().passes();
    for side in [0, 1] {
        // (The tooth on +X of the first gear lies on the line between the axes, that of the second one 9 degrees beside it.)
        for kept in [rib, tooth] {
            let with = |angle: f64| close().with(side, &keeping(kept, angle)).over(-12.0, 12.0);
            with(0.0).fails(&["0.0500mm in the roots"]);
            with(90.0).passes();
            // The way goes on to that tooth.
            with(90.0).over(-100.0, 100.0).fails(&["in the roots"]);
        }
    }
}

// Value: protects=tips count only over the part of the width that both gears share; fails_when=a shoulder above the other gear
// is taken for a tip in it; why_new=found by a second reader; seam=MotionReport::teeth
#[test]
fn a_shoulder_above_the_other_gear_is_no_tip_in_it() {
    // The second gear covers the lower 2 mm only. The first one has its tips off there, or 0.5 mm less far up than that.
    let narrow =
        "let t = spur_gear(1mm, 20, 20deg, 2mm, 0.2mm); return cut(t, ring(40mm, 21.7mm));";
    let off_to = |z: f64| {
        format!(
            "let t = {THINNED}; return cut(t, intersect(ring(40mm, 21.7mm), move(box(60mm, 60mm, 10mm), -30mm, -30mm, {}mm)));",
            z - 10.0
        )
    };
    let with = |z: f64| close().with(0, &off_to(z)).with(1, narrow);
    with(2.0).passes();
    with(1.5).fails(&["0.0500mm in the roots"]);
}

// Value: protects=tips whose edges are cut off as they are in real gears are what is left of them; fails_when=a tooth is taken
// for as wide at its tip as it is drawn; why_new=tips are read off the material; seam=MotionReport::teeth
// Expected: the drawn gears of 10 and 20 teeth lose 0.0085 mm of their play to the tips (`gear_drive/tests.rs`), with the edges
// of the wheel's tips cut off 0.2 mm deep nothing.
#[test]
fn tips_that_touch_first_are_told_and_with_their_edges_cut_off_are_not() {
    let mut pair = Pair::new([10, 20], 15.0).over(-20.0, 20.0);
    pair.then = [
        "return spur_gear(1mm, 10, 20deg, 4mm, 0.05mm);".into(),
        "return spur_gear(1mm, 20, 20deg, 4mm, 0.05mm);".into(),
    ];
    pair.passes();
    let says = "Tips touch up to 0.009mm before the flanks do";
    assert!(
        pair.teeth().detail.contains(says),
        "{}",
        pair.teeth().detail
    );
    let edge = |tooth: i32, way: i32| {
        format!(
            "rotate(move(rotate(move(box(1mm, 2mm, 8mm), 0mm, -1mm, -2mm), 0, 0, 1, {}deg), 10.9mm, {}mm, 0mm), 0, 0, 1, {}deg)",
            45 * way,
            0.25 * f64::from(way),
            18 * tooth
        )
    };
    let edges = (-4..=4).flat_map(|tooth| [edge(tooth, 1), edge(tooth, -1)]);
    let cut = edges.fold("t".to_string(), |of, edge| format!("cut({of}, {edge})"));
    let edges = format!("let t = spur_gear(1mm, 20, 20deg, 4mm, 0.05mm); return {cut};");
    pair.then[1] = edges;
    pair.passes();
    assert!(!pair.teeth().detail.contains("Tips touch"));
}

// Value: protects=a gear that lags turns the pairs behind it that much farther, and the teeth for that are asked for; fails_when=
// the way of the next pair is that of whole teeth; why_new=low tips pass now; seam=meshing::check
// Expected by hand: up to 0.02 mm on a working radius of 10.05 mm is 0.114 degrees either way.
#[test]
fn what_lags_turns_the_next_gears_farther() {
    let way = |tip: f64| {
        let pair = Pair::new(PLAIN.0, PLAIN.1).with(0, &turned_down(tip));
        let third = "let c = move(cut(spur_gear(1mm, 20, 20deg, 4mm), move(cylinder(5.6mm, 20mm, z), 0mm, 0mm, -5mm)), 40.2mm, 0mm, 0mm);\n    \
             let pin_c = move(cylinder(5mm, 10mm, z), 40.2mm, 0mm, 0mm);\n    \
             pivot(provide(plate.c, Seat { d: 5mm }, pin_c), provide(c.bore, Seat { d: 5.6mm }, pin_c));\n    \
             gear_drive(a, b);\n    gear_drive(b, c);\n    emit assembly(plate, a, b, c);";
        let plate = "move(cylinder(5mm, 12mm, z), 40.2mm, 0mm, -2mm), move(cylinder(5mm, 12mm, z), 0mm, 0mm, -2mm)";
        let source = pair
            .source()
            .replace("gear_drive(a, b);\n    emit assembly(plate, a, b);", third)
            .replacen("move(cylinder(5mm, 12mm, z), 0mm, 0mm, -2mm)", plate, 1);
        let result = compile(&source);
        assert!(result.accepted(), "{:#?}\n{source}", result.diagnostics);
        let design = result.design.expect("a design");
        let graph = datum_core::assembly::build_graph(&design);
        let mut backend = OcctBackend::new();
        let report = datum_core::motion_check::check_motion(&design, &graph, &mut backend);
        let [first, second] = &report.teeth[..] else {
            panic!("two gear drives: {:?}", report.teeth);
        };
        assert_eq!(first.detail.contains("lags up to"), tip < 10.5);
        assert_eq!(second.status, Status::Pass, "{}", second.detail);
        let ends = second.detail.split("over the whole way (").nth(1);
        let ends = ends.and_then(|e| e.split(" of the first").next());
        let ends = ends.expect("a way").split(" to ");
        let ends = ends.map(|e| e.trim_end_matches('°').parse::<f64>().expect("degrees"));
        ends.collect::<Vec<_>>()
    };
    let (whole, low) = (way(10.9), way(10.1));
    let farther = [whole[0] - low[0], low[1] - whole[1]];
    let near = farther.iter().all(|f| (f - 0.114).abs() < 0.011);
    assert!(near, "{whole:?}, {low:?}");
}
