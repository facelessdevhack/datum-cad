//! `gear_drive` on the finished parts of worm drives and of helical gears on crossed shafts. The limits are worked out from
//! the books' line of action for screw gears (Dubbel, KHK): how far beyond the pitch point it goes to the tips of either
//! gear, and which part of that lies along either axis.

use datum_core::discharge::Status;
use datum_core::gear_drive::meshing::Teeth;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// A first gear on a pin along Z in the origin and a second one on a pin along −Y, `distance` (mm) beside it on X.
struct Pair {
    /// Each as it is drawn, standing on `z = 0`, and its width.
    gears: [(String, f64); 2],
    distance: f64,
    /// How far the second one is turned (deg).
    spin: f64,
    /// How far (mm) beside the first one collars hold it on either side (`None`: none do; the second one always has some 0.1 mm
    /// beside it).
    collars: Option<f64>,
    /// The range (deg) of the pivot of the first gear (0) or of the second one, if one has any.
    range: Option<(usize, [f64; 2])>,
    /// What stands out of either gear: solids in its own frame, its middle in the origin.
    more: [Vec<String>; 2],
    /// What is taken of either gear after it is drawn, in the same frame.
    cut: [String; 2],
}

/// How far the wheel stands from the worm with 1 start and 5 degrees of lead: `1 / (2 · tan 5°) + teeth / 2`.
const WORM_RADIUS: f64 = 5.715026;

impl Pair {
    /// A worm with 1 start on a wheel with an even number of `teeth`, 4 mm wide. A thread passes the wheel 3π − 8 mm above the
    /// middle, so a tooth, half a pitch lower, has to stand 0.1460 mm below it there; from the wheel's lower face up to its
    /// middle the teeth turn on by 2 mm · tan 5°.
    fn worm(teeth: u32) -> Pair {
        let radius = 0.5 * f64::from(teeth);
        let spin = ((0.1460 / radius).asin() - 0.174977 / radius).to_degrees();
        Pair {
            gears: [
                ("worm(1mm, 1, 20deg, 16mm, 5deg, 0.05mm)".into(), 16.0),
                (
                    format!("helical_gear(1mm, {teeth}, 20deg, 4mm, 5deg, 0.05mm)"),
                    4.0,
                ),
            ],
            distance: WORM_RADIUS + 0.5 * f64::from(teeth),
            spin,
            collars: Some(0.1),
            range: Some((0, [-90.0, 90.0])),
            more: [vec![], vec![]],
            cut: ["".into(), "".into()],
        }
    }

    fn cut(mut self, side: usize, away: &str) -> Pair {
        self.cut[side] = format!(", {away}");
        self
    }

    /// The first gear cut off `half` (mm) above and below its middle, with its collars as near to it as before.
    fn short(mut self, half: f64) -> Pair {
        let off = 0.5 * self.gears[0].1 - half;
        self.collars = self.collars.map(|beside| beside - off);
        self.cut(0, &beyond(half))
    }

    fn source(&self) -> String {
        let d = self.distance;
        let [(a, long), (b, wide)] = &self.gears;
        let [cut_a, cut_b] = &self.cut;
        let range = |k: usize| match self.range {
            Some((of, [lo, hi])) if of == k => format!(", {lo}deg, {hi}deg"),
            _ => String::new(),
        };
        let (range_a, range_b) = (range(0), range(1));
        let with = |gear: &str, more: &[String]| match more.is_empty() {
            true => gear.to_string(),
            false => format!("fuse({gear}, {})", more.join(", ")),
        };
        let one = with("a", &self.more[0]);
        let aside: Vec<String> = self.more[1].iter().map(|s| format!("aside({s})")).collect();
        let other = with("b", &aside);
        let collars = |width: f64, beside: f64| {
            let z = 0.5 * width + beside;
            format!(
                "move(cylinder(7mm, 1mm, datum_z()), 0mm, 0mm, {z}mm), move(cylinder(7mm, 1mm, datum_z()), 0mm, 0mm, {}mm)",
                -z - 1.0
            )
        };
        let (half_a, half_b) = (0.5 * long, 0.5 * wide);
        let spin = self.spin;
        let (wall, collars_a, collars_b) = (
            d + 10.0,
            match self.collars {
                Some(beside) => collars(*long, beside),
                None => "pin()".into(),
            },
            collars(*wide, 0.1),
        );
        format!(
            "struct Seat {{ d: Length }}\n\
             fn pin() -> Solid {{ return move(cylinder(4mm, 60mm, datum_z()), 0mm, 0mm, -30mm); }}\n\
             fn aside(s: Solid) -> Solid {{ return move(rotate(s, 1, 0, 0, 90deg), {d}mm, 0mm, 0mm); }}\n\
             fn hole() -> Solid {{ return move(cylinder(4.6mm, 40mm, datum_z()), 0mm, 0mm, -20mm); }}\n\
             fn main() {{ process fdm;\n    \
             let a = move({a}, 0mm, 0mm, -{half_a}mm);\n    \
             let b = aside(move(rotate({b}, 0, 0, 1, {spin}deg), 0mm, 0mm, -{half_b}mm));\n    \
             let foot = fuse(move(box({wall}mm, 32mm, 3mm), -5mm, -5mm, -30mm), \
             move(box(10mm, 3mm, 35mm), {}mm, 27mm, -30mm));\n    \
             let frame = fuse(foot, pin(), {collars_a}, aside(pin()), aside(fuse({collars_b})));\n    \
             let one = cut({one}, fuse(hole(), hole(){cut_a}));\n    \
             let other = cut({other}, aside(fuse(hole(), hole(){cut_b})));\n    \
             pivot(provide(frame.a, Seat {{ d: 4mm }}, pin()), provide(one.c, Seat {{ d: 4.6mm }}, pin()){range_a});\n    \
             pivot(provide(frame.b, Seat {{ d: 4mm }}, aside(pin())), provide(other.c, Seat {{ d: 4.6mm }}, aside(pin())){range_b});\n    \
             gear_drive(a, b);\n    emit assembly(frame, one, other); }}\n",
            d - 5.0
        )
    }

    /// What the finished teeth are told, and whether the machine turns as drawn without a collision.
    fn turned(&self) -> (Teeth, Status) {
        let source = self.source();
        let result = compile(&source);
        assert!(result.accepted(), "{:#?}\n{source}", result.diagnostics);
        let design = result.design.expect("a design");
        let graph = datum_core::assembly::build_graph(&design);
        let report =
            datum_core::motion_check::check_motion(&design, &graph, &mut OcctBackend::new());
        let [teeth] = &report.teeth[..] else {
            panic!("one gear drive: {:?}", report.teeth);
        };
        (teeth.clone(), report.status())
    }

    fn holds(&self) -> Teeth {
        let (teeth, all) = self.turned();
        assert_eq!(teeth.status, Status::Pass, "{}", teeth.detail);
        assert_eq!(
            all,
            Status::Pass,
            "the machine does not turn: {}",
            teeth.detail
        );
        teeth
    }

    fn refused(&self) -> String {
        let (teeth, all) = self.turned();
        assert_eq!(teeth.status, Status::Fail, "{}", teeth.detail);
        assert_eq!(all, Status::Fail);
        teeth.detail
    }
}

/// The number of millimetres that stands behind `before`.
fn number_after(says: &str, before: &str) -> f64 {
    let rest = says.split_once(before).map(|s| s.1).unwrap_or_default();
    let number = rest.split_once("mm").map(|s| s.0.parse());
    number.and_then(Result::ok).unwrap_or(f64::NAN)
}

fn forty() -> Pair {
    Pair::worm(40)
}

/// Everything of the worm more than `half` (mm) above and below its middle.
fn beyond(half: f64) -> String {
    format!(
        "move(cylinder(20mm, 20mm, datum_z()), 0mm, 0mm, {half}mm), move(cylinder(20mm, 20mm, datum_z()), 0mm, 0mm, {}mm)",
        -half - 20.0
    )
}

#[test]
fn a_whole_worm_drive_holds_as_the_book_has_it() {
    let teeth = forty().holds();
    // (2.9212 mm + 2.5378 mm) / 2.9422 mm.
    let ratio = teeth.contact_ratio.expect("a ratio");
    assert!((ratio - 1.855).abs() < 0.01, "{ratio}");
    // Both threads are 0.05 mm thinner along the worm: across the teeth the play is 0.1 mm · cos 5°.
    assert!(teeth.detail.contains("play 0.100mm"), "{}", teeth.detail);
    // 0.1 mm of the lead of 3.1416 mm, and of the way round the wheel's pitch circle of 20 mm.
    assert!(
        teeth
            .detail
            .contains("(the first gear turns 11.46° in it, the second 0.29°)"),
        "{}",
        teeth.detail
    );
}

#[test]
fn every_tooth_is_asked_for_where_the_worm_has_no_range() {
    let mut pair = forty();
    pair.range = None;
    // (The machine is not judged as a whole: its wheel turns once round only in 40 turns of the worm, which asks for a range.)
    let (teeth, all) = pair.turned();
    assert_eq!((teeth.status, all), (Status::Pass, Status::Indeterminate));
    assert!(teeth.detail.contains("at every angle"), "{}", teeth.detail);
    let detail = pair.cut(1, &drilled(90.0)).refused();
    assert!(
        detail.contains("No pivot of the train has a range"),
        "{detail}"
    );
}

#[test]
fn a_worm_that_is_cut_short_holds_down_to_one_pair_of_teeth() {
    // One pitch on the line of action is 2.7555 mm along the worm, 1.3778 mm to either side, and 0.0996 mm round a point.
    forty().short(1.495).holds();
    let detail = forty().short(1.46).refused();
    assert!(detail.contains("the tooth of the first gear"), "{detail}");
    assert!(detail.contains("at a height of"), "{detail}");
}

#[test]
fn threads_that_are_turned_down_hold_down_to_one_pair_of_teeth() {
    // With the tips at 5.853 mm the way of the worm's tips beyond the pitch point is 0.4044 mm, and with the wheel's one pitch.
    let turned = |tip: f64| {
        let ring = format!(
            "cut(cylinder(20mm, 20mm, datum_z()), cylinder({}mm, 20mm, datum_z()))",
            2.0 * tip
        );
        format!("move({ring}, 0mm, 0mm, -10mm)")
    };
    let once = |tip: f64| {
        let mut pair = forty().cut(0, &turned(tip));
        pair.range = Some((0, [-180.0, 180.0]));
        pair
    };
    // (Over a whole turn of the worm: a shorter way need not come to the place where no teeth touch.)
    once(5.875).holds();
    let detail = once(5.83).refused();
    assert!(detail.contains("its drawn flank is there from"), "{detail}");
}

/// A hole of 3 mm through a tooth of the wheel, `angle` (deg) round from its `+X`.
fn drilled(angle: f64) -> String {
    let [x, y] = [
        20.0 * angle.to_radians().cos(),
        20.0 * angle.to_radians().sin(),
    ];
    format!("move(cylinder(3mm, 20mm, datum_z()), {x:.4}mm, {y:.4}mm, -10mm)")
}

#[test]
fn a_tooth_that_the_wheel_lacks_is_refused_where_the_worm_comes() {
    // The worm is on the wheel's own -X.
    let detail = forty().cut(1, &drilled(180.0)).refused();
    assert!(detail.contains("the tooth of the second gear"), "{detail}");
    forty().cut(1, &drilled(90.0)).holds();
}

/// What is taken of a wheel to leave its hub and what is within `half` (mm) of its middle plane on the side of the worm.
fn but_a_sector(half: f64) -> String {
    let kept = format!(
        "fuse(cylinder(12mm, 20mm, datum_z()), move(box(22mm, {}mm, 20mm), -22mm, -{half}mm, 0mm))",
        2.0 * half
    );
    format!("move(cut(cylinder(60mm, 20mm, datum_z()), {kept}), 0mm, 0mm, -10mm)")
}

#[test]
fn a_sector_of_a_wheel_holds_as_far_as_its_teeth_go() {
    // In half a turn of the worm one tooth of the wheel is enough. It stands 0.146 mm below the middle, 1.5208 mm thick, so its
    // flanks pass the pitch point 0.614 mm above and 0.906 mm below; they touch 2.7555 / 3.1416 as far off the middle (one pitch on the
    // line of action along the worm, and its lead), 0.795 mm, and that place goes over the wheel by 0.386 mm in a turn of the worm:
    // from 0.70 mm to 0.90 mm off the wheel's middle. The other flank next to it on that side is 2.7555 mm farther.
    forty().cut(1, &but_a_sector(5.7)).holds();
    let detail = forty().cut(1, &but_a_sector(0.8)).refused();
    assert!(detail.contains("the tooth of the second gear"), "{detail}");
}

#[test]
fn a_sector_of_a_wheel_beside_a_worm_that_nothing_keeps_from_sliding_is_undecided() {
    forty().cut(1, &but_a_sector(1.1)).holds();
    // Nothing keeps the worm from sliding along its pin, which turns the wheel past its teeth.
    let mut loose = forty().cut(1, &but_a_sector(1.1));
    loose.collars = None;
    let (teeth, all) = loose.turned();
    assert_eq!(
        (teeth.status, all),
        (Status::Indeterminate, Status::Indeterminate)
    );
    assert!(
        teeth.detail.contains("slide on their pins"),
        "{}",
        teeth.detail
    );
}

/// A wheel with `teeth` as [`Pair::worm`] has it, but 2 mm wide on a worm of 4 mm, which is turned by 5 degrees either way: tips
/// that jam are found at far less cost on it.
fn small_drive(teeth: u32) -> Pair {
    let mut pair = Pair::worm(teeth).short(2.0);
    pair.gears[1] = (
        format!("helical_gear(1mm, {teeth}, 20deg, 2mm, 5deg, 0.05mm)"),
        2.0,
    );
    // (From the lower face up to the middle the teeth turn on by 1 mm · tan 5° only.)
    pair.spin += (0.087489 / (0.5 * f64::from(teeth))).to_degrees();
    pair.range = Some((0, [-5.0, 5.0]));
    pair
}

#[test]
fn a_worm_tip_clears_the_undercut_but_the_wheel_still_needs_contact() {
    // At 5° lead, project the worm's tip across the width of the wheel.
    // From each tip point subtract the wheel angle advanced by 1/z of
    // the worm turn. Against the rolled rack the 10-tooth wheel leaves
    // the full half-play (0.05 mm). Eight teeth lack a full contact pitch.
    let ten = Pair::worm(10).holds();
    assert!(!ten.detail.contains("Tips touch"), "{}", ten.detail);
    let eight = compile(&small_drive(8).source());
    assert!(
        eight
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0526")
                && d.message.contains("contact ratio")
                && d.message.contains("at least 1")),
        "{:?}",
        eight.diagnostics
    );
}

// Value: protects=a worm that slides on its pin has to find its wheel wherever it gets; fails_when=it is asked only where the worm is
// drawn; why_new=such a drive passed (second reader); seam=meshing::check. By the books' line of action a worm of 3.2 mm loses its
// wheel when it slides by 2.3768 + 1.6 - 0.0996 - 2.7555 = 1.12 mm.
#[test]
fn a_short_worm_holds_only_as_far_as_it_slides_past_its_wheel() {
    let slides = |by: f64| {
        let mut pair = forty().short(1.6);
        pair.collars = pair.collars.map(|beside| beside - 0.1 + by);
        pair
    };
    slides(1.0).holds();
    let (teeth, all) = slides(2.0).turned();
    assert_eq!(
        (teeth.status, all),
        (Status::Indeterminate, Status::Indeterminate),
        "{}",
        teeth.detail
    );
    assert!(
        teeth.detail.contains("wherever they get"),
        "{}",
        teeth.detail
    );
    // With no range it is the same.
    let mut round = slides(2.0);
    round.range = None;
    assert_eq!(round.turned().0.status, Status::Indeterminate);
}

// Value: protects=a sound drive with a tooth missing beside its way and some end float passes; fails_when=only what of the worm is there
// at every place that it slides to is asked for; why_new=found by a second reader; seam=GearDrive::gap_across
#[test]
fn end_float_does_not_add_up_at_both_ends_of_a_worm() {
    let mut pair = forty().short(1.6).cut(1, &drilled(90.0));
    pair.range = Some((0, [-180.0, 180.0]));
    pair.collars = pair.collars.map(|beside| beside + 0.05);
    pair.holds();
}

/// The ring that is left of a cylinder of 40 mm outside of the radius `r`, `long` (mm) about the middle.
fn outside(r: f64, long: f64) -> String {
    let (d, half) = (2.0 * r, 0.5 * long);
    format!(
        "move(cut(cylinder(60mm, {long}mm, datum_z()), cylinder({d}mm, {long}mm, datum_z())), 0mm, 0mm, -{half}mm)"
    )
}

// Value: protects=what stands in the roots of the finished wheel is met by the tips of the worm; fails_when=the roots are asked as they
// are drawn; why_new=found by a second reader; seam=GearDrive::tips_across. By hand: the tips come to 10.715 - 6.715 = 4 mm.
#[test]
fn roots_that_are_filled_are_in_the_way_of_the_worm() {
    // (The worm and the range cut short: what stands in the roots is met at the middle, at every angle.)
    let mut filled = Pair::worm(10).short(2.0);
    filled.range = Some((0, [-5.0, 5.0]));
    filled.more[1] = vec!["move(cylinder(8.3mm, 4mm, datum_z()), 0mm, 0mm, -2mm)".into()];
    let detail = filled.refused();
    assert!(
        detail.contains("in the roots of the second one"),
        "{detail}"
    );
    // (The drawn roots are 3.75 mm from the axis. The triangles of a cylinder lie inside of it.)
    let ground = number_after(&detail, "in the roots of the second one (");
    assert!((ground - 4.15).abs() < 0.005, "{detail}");
}

// Value: protects=tips count where they come to the mate; fails_when=the farthest tip anywhere on the worm is asked; why_new=found by a
// second reader; seam=GearDrive::tips_across. By hand, with the shafts 15.415 mm apart: the worm's tips of 6.6 mm stand 0.065 mm before
// the wheel's roots (8.75 mm), those of 6.715 mm from 3 mm beside the middle on hypot(8.7, 3) - 8.75 = 0.45 mm.
#[test]
fn a_worm_that_is_relieved_in_the_middle_may_stand_closer() {
    let mut close = Pair::worm(20);
    close.gears[0].0 = "worm(1mm, 1, 20deg, 16mm, 5deg, 0.4mm)".into();
    close.gears[1].0 = "helical_gear(1mm, 20, 20deg, 4mm, 5deg, 0.4mm)".into();
    close.distance = 15.415;
    let mut close = close.cut(1, &outside(10.88, 20.0));
    let relieved = Pair {
        gears: close.gears.clone(),
        more: close.more.clone(),
        cut: close.cut.clone(),
        ..close
    };
    // (What stands in the roots does so at every angle: a short range finds it.)
    close.range = Some((0, [-5.0, 5.0]));
    let detail = close.refused();
    assert!(
        detail.contains("in the roots of the second one"),
        "{detail}"
    );
    relieved.cut(0, &outside(6.6, 6.0)).holds();
}

#[test]
fn helical_gears_on_crossed_shafts_hold_where_their_faces_meet() {
    // 18 and 24 teeth at 45°: the teeth touch from 2.1219 mm on the one side to 2.2219 mm on the other along the axis of the
    // first gear, one pitch is 1.4732 mm there, and round a point 0.0707 mm have to be there: 0.8073 mm to either side.
    let pair = || Pair {
        gears: [
            (
                "helical_gear(1mm, 18, 20deg, 8mm, 45deg, 0.05mm)".into(),
                8.0,
            ),
            (
                "helical_gear(1mm, 24, 20deg, 8mm, 45deg, 0.05mm)".into(),
                8.0,
            ),
        ],
        distance: 21.0,
        // (A tooth of each on +X at its lower face, both as far below the middle: half a pitch of the second one.)
        spin: -7.5,
        collars: Some(0.1),
        range: Some((0, [-60.0, 60.0])),
        more: [vec![], vec![]],
        cut: ["".into(), "".into()],
    };
    let ratio = pair().holds().contact_ratio.expect("a ratio");
    // (3.0985 mm + 3.2447 mm) / 2.1513 mm, less what the flats of the teeth stand back at the tips.
    assert!(ratio > 2.85 && ratio < 2.95, "{ratio}");
    pair().short(0.84).holds();
    let detail = pair().short(0.77).refused();
    assert!(detail.contains("the tooth of the first gear"), "{detail}");
}

/// A worm of 40 mm with a peg that reaches 9.6 mm out at 17.1 mm above its middle, drawn at the angle `peg` (deg), and a wheel with a
/// finger 24 mm long beside its face, which turns from 0 to 33 degrees.
fn finger_and_peg(peg: f64) -> Status {
    let mut pair = forty();
    pair.gears[0] = ("worm(1mm, 1, 20deg, 40mm, 5deg, 0.05mm)".into(), 40.0);
    // (Drawn from 20 mm below the middle a thread passes the wheel 6π − 20 mm above it, half a pitch above that a tooth: 0.5664 mm
    // higher than on the worm of 16 mm.)
    pair.spin -= (0.5664_f64 / 20.0).to_degrees();
    pair.range = Some((1, [0.0, 33.0]));
    pair.more[0] = vec![format!(
        "rotate(move(box(6.6mm, 0.5mm, 0.4mm), 3mm, -0.25mm, 16.9mm), 0, 0, 1, {peg}deg)"
    )];
    pair.more[1] = vec![
        "rotate(move(box(12mm, 0.4mm, 2mm), 12mm, -0.2mm, 2mm), 0, 0, 1, 104.85deg)".into(),
        "rotate(move(box(5mm, 0.4mm, 3mm), 12mm, -0.2mm, 1mm), 0, 0, 1, 104.85deg)".into(),
    ];
    let (teeth, all) = pair.turned();
    assert_eq!(teeth.status, Status::Pass, "{}", teeth.detail);
    all
}

#[test]
fn a_peg_on_a_worm_meets_a_finger_on_its_wheel_in_one_turn_only() {
    // The tip of the finger comes to the height of the peg, 25.715 - 24 * cos 45.9 = 9 mm beside the worm's axis, when the wheel has
    // turned by 29.25 degrees and the worm 40 times as far, 3.25 turns. Its thread is a right-hand one: seen from above it turns
    // counterclockwise with its wheel. There the peg points 18.6 degrees back from +X, at the finger, if it was drawn 90 degrees
    // before that, and away from it if it was drawn on the other side (where a worm that turned the other way would meet it, the
    // test below).
    assert_eq!(finger_and_peg(-108.6), Status::Fail);
}

#[test]
fn a_peg_on_the_other_side_of_a_worm_passes_the_finger_on_its_wheel() {
    assert_eq!(finger_and_peg(71.4), Status::Pass);
}

// Value: protects=the finished flanks of a left-handed worm are read as they lie, and those of a mirror image are not taken for those of
// the worm that it was made of; fails_when=the hand is lost on the way to the finished part; why_new=only right-handed worms were
// read there; seam=none
#[test]
fn a_left_handed_worm_holds_and_a_mirrored_one_is_refused() {
    let mut left = forty();
    left.gears[0].0 = "worm(1mm, 1, 20deg, 16mm, -5deg, 0.05mm)".into();
    left.gears[1].0 = "helical_gear(1mm, 40, 20deg, 4mm, -5deg, 0.05mm)".into();
    // The wheel is seen from its other face: its lower face has the teeth where the upper one had them, 4 mm * tan(5 deg) on.
    left.spin += (4.0 * 5f64.to_radians().tan() / 20.0).to_degrees();
    let ratio = left.holds().contact_ratio.expect("a ratio");
    assert!((ratio - 1.855).abs() < 0.01, "{ratio}");
    // (The limit of the right-handed one.)
    let short = left.short(1.46);
    let detail = short.refused();
    assert!(detail.contains("the tooth of the first gear"), "{detail}");
    let mut mirrored = short;
    mirrored.gears[0].0 = "mirror(worm(1mm, 1, 20deg, 16mm, 5deg, 0.05mm), 0, 1, 0)".into();
    let result = compile(&mirrored.source());
    let said = format!("{:?}", result.diagnostics);
    assert!(
        !result.accepted() && said.contains("mirror image"),
        "{said}"
    );
}
