//! A part that slides out along its guide and is then lifted off: where it turns is measured on the
//! machine, not read off its own length.

#![cfg(feature = "occt")]

use std::process::Command;

/// `datum assembly` of `source`: the exit code, the line of the order, and the step that puts `part` in.
fn assembly(source: &str, part: &str) -> (Option<i32>, String, String) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("machine.datum");
    std::fs::write(&path, source).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .env("DATUM_GATE_CACHE", "off")
        .arg("assembly")
        .arg(&path)
        .output()
        .unwrap();
    let said = String::from_utf8(out.stdout).unwrap();
    let verdict = |l: &&str| {
        let l = l.trim_start();
        l.starts_with("ORDERED: ")
            || l.starts_with("NO-ORDER: ")
            || l.starts_with("INDETERMINATE: ")
    };
    let order = said
        .lines()
        .rfind(verdict)
        .unwrap_or_else(|| panic!("{said}"));
    let step = |l: &&str| l.contains(&format!("`{part}` ")) && l.contains("into place");
    let step = said.lines().find(step).unwrap_or_default();
    (out.status.code(), order.to_string(), step.to_string())
}

/// That no way was found. (Nothing proves that there is none: no part is wider than what it has to get through.)
fn not_found(code: Option<i32>, order: &str) -> bool {
    code == Some(3) && order.starts_with("INDETERMINATE: no way found for ")
}

/// How far (mm) the last leg of a step goes: "…, then 31.9 mm toward −X into place."
fn last_leg(step: &str) -> f64 {
    let (_, last) = step
        .rsplit_once("then ")
        .unwrap_or_else(|| panic!("{step}"));
    let number = last.split_once(" mm").map(|l| l.0.parse());
    number
        .and_then(Result::ok)
        .unwrap_or_else(|| panic!("{step}"))
}

/// It goes in along the groove for `way` mm and what is between that and `room`.
fn slides_in(source: &str, (way, room): (f64, f64), then: &str) {
    let (_, order, step) = assembly(source, "pump");
    assert!(order.starts_with("ORDERED: "), "{order}");
    let length = last_leg(&step);
    assert!(way < length && length < room, "{step}");
    assert!(step.contains(then), "{step}");
}

/// The machine of issue #501: a pump with a tenon in a T-groove that is open at the front of the bed after
/// 31 mm, and a post `gap` mm in front of the bed, 0.2 mm more from the nose of the pump. The plate goes
/// on last, with one screw.
fn pump(gap: f64) -> String {
    format!(
        "struct Seat {{ d: Length }}
struct Panel {{ d: Length, t: Length }}
fn blk(x0: Length, x1: Length, y: Length, z0: Length, z1: Length) -> Solid {{
    return move(box(x1 - x0, 2.0 * y, z1 - z0), x0, -y, z0);
}}
fn along_x(d: Length, l: Length, x: Length, y: Length, z: Length) -> Solid {{
    return move(rotate(cylinder(d, l, datum_z()), 0, 1, 0, 90deg), x, y, z);
}}
fn main() {{
    process fdm;
    let gap = {gap}mm;
    let bed = fuse(blk(-20mm, 40mm, 16mm, 0mm, 25mm), blk(-20mm, 50mm + gap, 16mm, 0mm, 4mm),
                   blk(40mm + gap, 50mm + gap, 16mm, 0mm, 60mm));
    let groove = fuse(blk(9mm, 41mm, 2mm, 20mm, 26mm), blk(9mm, 41mm, 4mm, 17mm, 21mm));
    let hole = move(rotate(printed_thread_hole(8mm, 1.25mm, 10mm), 0, 1, 0, -90deg), 40mm, 9mm, 12mm);
    let base = cut(bed, fuse(groove, hole));
    let pump = reference(fuse(blk(0mm, 39.8mm, 10mm, 25mm, 45mm), blk(9mm, 20mm, 1.8mm, 19mm, 26mm),
                              blk(9mm, 20mm, 3.8mm, 17.2mm, 19.8mm)));
    rail(provide(base.groove, Seat {{ d: 1mm }}, along_x(1mm, 31mm, 9mm, 0mm, 18mm)),
         provide(pump.tenon, Seat {{ d: 1mm }}, along_x(1mm, 11mm, 9mm, 0mm, 18mm)), 0mm, 0.2mm);
    let plate = cut(blk(40mm, 44mm, 16mm, 5mm, 35mm), along_x(9mm, 6mm, 39mm, 9mm, 12mm));
    let front = along_x(8mm, 0.2mm, 40mm, 9mm, 12mm);
    panel_mount(provide(base.front, Panel {{ d: 9mm, t: 4mm }}, front), provide(plate.back, Panel {{ d: 9mm, t: 4mm }}, front));
    let thread = printed_thread(8mm, 1.25mm, 8mm);
    let bolt = fuse(thread, move(cylinder(6mm, 4.02mm, datum_z()), 0mm, 0mm, -4.01mm),
                    move(extrude(regular_profile(6, 13mm), 5mm, datum_z()), 0mm, 0mm, -9mm));
    screw(hole, thread);
    emit assembly(base, pump, plate, bolt);
}}
"
    )
}

// Value: protects=a bought part that leaves its groove after 31 mm goes in in front of a post 32.7 mm from
// its nose, and the step says how far it slides; 1 mm nearer than it needs it goes in in no way, and the
// message does not offer to take it out of the check; fails_when=the first leg is as long as the part and
// 2 mm (41.8 mm: no way found, `place(pump);`), or a length is believed without a sweep; why_new=#501;
// seam=none; no_claim=which way it turns.
#[test]
fn a_part_turns_aside_where_its_groove_ends() {
    slides_in(&pump(32.5), (31.0, 32.7), "moving down (−Z), then ");
    assert_eq!(assembly(&pump(32.5), "pump").0, Some(0));
    let (code, order, _) = assembly(&pump(29.8), "pump");
    assert!(not_found(code, &order), "{order}");
    // (To the post: 29.8 mm from the bed, and 0.2 mm more from the nose.)
    let far = "taken out of its place, it comes 30 mm toward +X, and there `base` (part #0) is in its way";
    assert!(order.contains(far), "{order}");
    assert!(!order.contains("place("), "{order}");
}

/// The same groove without the plate, between two walls, everything turned as `turned` says. `pump`: how the
/// pump is made of its `body`; `more`: what else there is, and `parts` of the assembly.
struct Walled {
    gap: f64,
    turned: &'static str,
    pump: &'static str,
    /// How high the flange of the tenon goes.
    flange: &'static str,
    more: String,
    parts: &'static str,
}

impl Walled {
    fn new(gap: f64) -> Walled {
        Walled {
            gap,
            turned: "s",
            pump: "body",
            flange: "19.8mm",
            more: String::new(),
            parts: "",
        }
    }

    fn source(&self) -> String {
        let Walled {
            gap,
            turned,
            pump,
            flange,
            more,
            parts,
        } = self;
        format!(
            "struct Seat {{ d: Length }}
fn blk(x0: Length, x1: Length, y: Length, z0: Length, z1: Length) -> Solid {{
    return move(box(x1 - x0, 2.0 * y, z1 - z0), x0, -y, z0);
}}
fn along_x(l: Length, x: Length) -> Solid {{
    return move(rotate(cylinder(1mm, l, datum_z()), 0, 1, 0, 90deg), x, 0mm, 18mm);
}}
fn turned(s: Solid) -> Solid {{ return {turned}; }}
fn main() {{
    process fdm;
    let front = 40mm + {gap}mm;
    let hollow = blk(-20mm, front, 16mm, 4mm, 61mm);
    let bed = fuse(cut(blk(-24mm, front + 4mm, 20mm, 0mm, 60mm), hollow), blk(-21mm, 40mm, 17mm, 3mm, 25mm));
    let base = turned(cut(bed, fuse(blk(9mm, 41mm, 2mm, 20mm, 26mm), blk(9mm, 41mm, 4mm, 17mm, 21mm))));
    let body = turned(fuse(blk(0mm, 39.8mm, 10mm, 25mm, 45mm), blk(9mm, 20mm, 1.8mm, 19mm, 26mm),
                           blk(9mm, 20mm, 3.8mm, 17.2mm, {flange})));
    let pump = {pump};
    rail(provide(base.groove, Seat {{ d: 1mm }}, turned(along_x(31mm, 9mm))),
         provide(pump.tenon, Seat {{ d: 1mm }}, turned(along_x(11mm, 9mm))), 0mm, 0.2mm);
{more}    emit assembly(base, pump{parts});
}}
"
        )
    }
}

// Value: protects=the same for a part that is made, and for a machine that stands at 45 degrees on the
// ground, or tilted, where neither the way along the groove nor the way out of it is one of the world;
// fails_when=lengths are read off boxes along the world, or a part turns aside along the world alone;
// why_new=#501; seam=none; no_claim=a path with turns (`cli_rigid_paths`).
#[test]
fn it_turns_aside_however_the_machine_stands() {
    for (turned, then) in [
        ("s", "moving down (−Z), then "),
        ("rotate(s, 0, 0, 1, 45deg)", "moving down (−Z), then "),
        ("rotate(s, 0, 1, 0, 30deg)", "moving along (-0.500, "),
    ] {
        let machine = |gap: f64| Walled {
            turned,
            ..Walled::new(gap)
        };
        slides_in(&machine(32.0).source(), (31.0, 32.2), then);
        let (code, order, _) = assembly(&machine(30.0).source(), "pump");
        assert!(not_found(code, &order), "{turned}: {order}");
    }
}

// Value: protects=what is fixed to the part goes along with it, and counts where it sticks out: with a
// plug on its nose that takes 1 mm of the room the pump goes in in one step, and with one that takes 3 mm
// the plug has a step of its own; fails_when=only the part itself is asked how far it goes, or its load is
// taken off it for nothing; why_new=#501; seam=none.
#[test]
fn what_is_on_the_part_goes_along_when_it_turns() {
    for (long, together) in [(1, true), (3, false)] {
        let mut machine = Walled::new(32.5);
        machine.more = format!(
            "    let plug = reference(blk(39.8mm, {}mm, 3mm, 32mm, 38mm));
    let at = move(cylinder(1mm, 1mm, datum_z()), 39.8mm, 0mm, 35mm);
    attach(provide(pump.plug, Seat {{ d: 1mm }}, at), provide(plug.pump, Seat {{ d: 1mm }}, at));
",
            39.8 + f64::from(long)
        );
        machine.parts = ", plug";
        let source = machine.source();
        let room = if together { 31.7 } else { 32.7 };
        slides_in(&source, (31.0, room), "moving down (−Z), then ");
        let (_, order, _) = assembly(&source, "pump");
        assert_eq!(
            order.ends_with("insert parts #1"),
            together,
            "{long}: {order}"
        );
    }
}

// Value: protects=the search with springs gives a part the same ways: with a cap on a coil beside it the
// pump goes in where its groove ends, also at 45 degrees, and still not 1 mm too near; fails_when=only the
// search along the mates measures where a part may turn (W0832, "the withdrawal of `pump` collides with
// `base`"), or the message offers `place(pump);`; why_new=#501; seam=none; no_claim=what the spring does.
#[test]
fn it_turns_aside_beside_a_spring() {
    for turn in ["s", "rotate(s, 0, 0, 1, 45deg)"] {
        let machine = |gap: f64| Walled {
            turned: turn,
            pump: "reference(body)",
            more: BESIDE.to_string(),
            parts: ", stand, cap",
            ..Walled::new(gap)
        };
        let (_, order, step) = assembly(&machine(32.0).source(), "pump");
        assert!(order.starts_with("ORDERED: "), "{turn}: {order}");
        let length = last_leg(&step);
        assert!(31.0 < length && length < 32.2, "{turn}: {step}");
        let (code, order, _) = assembly(&machine(30.0).source(), "pump");
        assert!(
            code == Some(3) && order.starts_with("INDETERMINATE: "),
            "{turn}: {order}"
        );
        assert!(
            order.contains("`pump` (part #1) finds no way in"),
            "{order}"
        );
        assert!(!order.contains("place("), "{order}");
    }
}

/// A stand with a rod on the ground part, and a cap on a coil over that.
const BESIDE: &str = "    let z = datum_z();
    let pin = move(cylinder(13mm, 34mm, z), -60mm, -50mm, 4mm);
    let stand = fuse(move(box(48mm, 24mm, 4mm), -72mm, -62mm, 0mm), move(box(8mm, 24mm, 32mm), -32mm, -62mm, 4mm), pin);
    let bore = move(cylinder(13.6mm, 5mm, z), -60mm, -50mm, 36mm);
    let cap = cut(move(box(48mm, 24mm, 4mm), -72mm, -62mm, 36mm), bore);
    let m = cylinder(1mm, 1mm, z);
    glue(provide(base.stand, Seat { d: 1mm }, move(m, -24mm, -40mm, 2mm)), provide(stand.base, Seat { d: 1mm }, move(m, -24mm, -40mm, 2mm)));
    glue(provide(stand.deck, Seat { d: 1mm }, move(m, -28mm, -50mm, 36mm)), provide(cap.deck, Seat { d: 1mm }, move(m, -28mm, -50mm, 36mm)));
    spring(provide(stand.seat, Seat { d: 18mm }, pin), provide(cap.seat, Seat { d: 18mm }, bore),
           compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(provide(stand.rod, Seat { d: 13mm }, pin), 0.7mm));
";

// Value: protects=a lid that has to be shifted by some mm to come under an opening is shifted and lifted
// out, in a design without a screw or a joint too, and its step says so; with an opening 1 mm narrower than
// the lid there is no way; fails_when=such a way is only found by the steps of the search for a path with
// turns, which a pocket in the lid uses up (#461); why_new=#461; seam=none; no_claim=a shift that is not
// along an axis or a diagonal.
#[test]
fn a_lid_is_shifted_under_its_opening() {
    let case = |wide: f64| {
        format!(
            "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let bores = fuse(move(cylinder(3.4mm, 7mm, z), 20.2mm, 18mm, -1mm), move(cylinder(6.6mm, 5mm, z), 20.2mm, 18mm, 1.8mm));
    let base = cut(box(40.4mm, 35.9mm, 5mm), bores);
    let lid = cut(move(box(40.4mm, 35.9mm, 15.4mm), 0mm, 0mm, 5mm), move(cylinder(12mm, 4mm, z), 20.2mm, 18mm, 4mm));
    let on = move(m, 3mm, 3mm, 5mm);
    glue(provide(base.lid, Seat {{ d: 1mm }}, on), provide(lid.base, Seat {{ d: 1mm }}, on));
    let case = reference(cut(move(box(70.8mm, 66.3mm, 42.6mm), -15.2mm, -15.2mm, -12mm),
                             fuse(move(box(50.8mm, 46.3mm, 24.6mm), -5.2mm, -5.2mm, 0mm),
                                  move(cylinder(2.5mm, 9mm, z), 20.2mm, 18mm, -8.5mm),
                                  move(box({wide}mm, 39.1mm, 20mm), -3.2mm, -5.1mm, 23.6mm))));
    let fix = move(m, 3mm, 32.9mm, 0mm);
    attach(provide(base.fix, Seat {{ d: 1mm }}, fix), provide(case.fix, Seat {{ d: 1mm }}, fix));
    emit assembly(base, lid, case);
}}
"
        )
    };
    // (It is free where it is shifted by 0.2 to 3.2 mm toward −X and by 1.9 to 5.1 mm toward −Y.)
    let (code, order, step) = assembly(&case(43.4), "lid");
    assert!(code == Some(0) && order.starts_with("ORDERED: "), "{order}");
    let then = step.contains("moving down (−Z), then ");
    assert!(then && step.contains("diagonally toward +X +Y"), "{step}");
    let shift = last_leg(&step) / 2f64.sqrt();
    assert!(1.9 < shift && shift < 3.2, "{step}");
    let (code, order, _) = assembly(&case(40.0), "lid");
    assert!(not_found(code, &order), "{order}");
}

/// A lid of 40 x 36 x 15 mm glued on the floor of a pocket that is 0.1 mm wider at the back and the sides and
/// `front` mm at the front, with a lip that reaches `over` mm over its rear edge, 0.1 mm above it.
fn lipped(front: f64, over: f64) -> String {
    format!(
        "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let shell = move(box(46mm, 42mm, 27mm), -3mm, -3mm, 0mm);
    let hollow = move(box(40.2mm, 36.1mm + {front}mm, 23mm), -0.1mm, -0.1mm, 5mm);
    let lip = move(box(40.2mm, 0.1mm + {over}mm, 2mm), -0.1mm, -0.1mm, 20.1mm);
    let base = fuse(cut(shell, hollow), lip);
    let lid = move(box(40mm, 36mm, 15mm), 0mm, 0mm, 5mm);
    let on = move(m, 3mm, 3mm, 5mm);
    glue(provide(base.lid, Seat {{ d: 1mm }}, on), provide(lid.base, Seat {{ d: 1mm }}, on));
    emit assembly(base, lid);
}}
"
    )
}

// Value: protects=a lid that has to be shifted by less than 1 mm to come past a lip is shifted and lifted
// out, down to a shift of a tenth of a mm, and with a lip that reaches farther than the lid can be shifted
// there is no way; fails_when=a way shorter than 1 mm is taken for play (none found); why_new=#461; seam=none.
#[test]
fn a_shift_of_less_than_a_millimetre_is_a_way() {
    for (front, over) in [(0.8, 0.4), (0.8, 0.6), (0.15, 0.05)] {
        let (code, order, step) = assembly(&lipped(front, over), "lid");
        assert!(code == Some(0), "{front} {over}: {order}");
        // (The step tells a tenth, or two places of it.)
        let shift = last_leg(&step);
        assert!(
            over - 0.01 <= shift && shift <= front + 0.01,
            "{front} {over}: {step}"
        );
        assert!(step.contains("toward −Y into place"), "{step}");
    }
    let (code, order, _) = assembly(&lipped(0.8, 0.9), "lid");
    assert!(not_found(code, &order), "{order}");
}

// Value: protects=a way that is a little tilted is not told as one along an axis: followed for the 31 mm
// that the tenon is in the groove, what the step says stays within 0.01 mm of the groove; fails_when=a
// direction within 0.08 degrees of an axis is named after it ("toward −X": 0.04 mm off, twice the play over
// the tenon), or told with too few digits; why_new=#501; seam=none.
#[test]
fn a_tilted_way_is_not_named_after_an_axis() {
    let mut machine = Walled::new(32.0);
    machine.turned = "rotate(s, 0, 1, 0, 0.075deg)";
    machine.flange = "20.98mm";
    let (_, order, step) = assembly(&machine.source(), "pump");
    assert!(order.starts_with("ORDERED: "), "{order}");
    let (_, last) = step
        .rsplit_once(" mm along (")
        .unwrap_or_else(|| panic!("{step}"));
    let (vector, _) = last.split_once(')').unwrap_or_else(|| panic!("{step}"));
    let said: Vec<f64> = vector.split(", ").map(|v| v.parse().unwrap()).collect();
    let tilt = 0.075f64.to_radians();
    let groove = [-tilt.cos(), 0.0, tilt.sin()];
    let off = (0..3).map(|k| (said[k] - groove[k]).powi(2)).sum::<f64>();
    assert!(off.sqrt() * 31.0 <= 0.01, "{step}");
}

/// `datum assembly` of `source`: the line of the order, at how many poses its meshes were judged, and how
/// many of those are the dear ones: the bodies touch, or the meshes do not say.
fn poses_judged(source: &str) -> (String, usize, usize) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("machine.datum");
    std::fs::write(&path, source).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_ASSEMBLY_PROFILE", "1")
        .arg("assembly")
        .arg(&path)
        .output()
        .unwrap();
    let [said, err] = [out.stdout, out.stderr].map(|s| String::from_utf8(s).unwrap());
    let verdict = |l: &&str| l.starts_with("ORDERED: ") || l.starts_with("NO-ORDER: ");
    let order = said.lines().find(verdict);
    let order = order.unwrap_or_else(|| panic!("{said}{err}")).to_string();
    let counts = |l: &&str| l.contains("mesh judge: ") && l.contains(" apart, ");
    let counts = err.lines().rfind(counts).unwrap_or_else(|| panic!("{err}"));
    let (_, counts) = counts.split_once("mesh judge: ").unwrap();
    let count = |what: &str| -> usize {
        let found = counts.split(", ").find_map(|c| c.strip_suffix(what));
        found.unwrap_or_else(|| panic!("{counts}")).parse().unwrap()
    };
    let [apart, touch, deep, collide, unsure] =
        [" apart", " touch", " deep", " collide", " unsure"].map(count);
    let dear = touch + unsure;
    (order, apart + deep + collide + dear, dear)
}

/// A plate of 100 x 40 x 4 mm glued on a base, round a post of 10 mm that is 30 mm high, in a hole of `bore`
/// mm; `more` before the assembly, and more `parts` in it.
fn on_a_post(bore: f64, more: &str, parts: &str) -> String {
    format!(
        "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let post = move(cylinder(10mm, 30.5mm, z), 30mm, 20mm, 7.5mm);
    let head = move(cylinder(18mm, 6mm, z), 90mm, 20mm, 37.5mm);
    let base = fuse(box(120mm, 40mm, 8mm), post, move(cylinder(10mm, 30.5mm, z), 90mm, 20mm, 7.5mm), head);
    let lid = cut(move(box(50mm, 30mm, 4mm), 5mm, 5mm, 8mm), move(cylinder({bore}mm, 6mm, z), 30mm, 20mm, 7mm));
    let on = move(m, 10mm, 10mm, 8mm);
    glue(provide(base.lid, Seat {{ d: 1mm }}, on), provide(lid.base, Seat {{ d: 1mm }}, on));
{more}    emit assembly(base, lid{parts});
}}
"
    )
}

/// A stand with a rod beside that base, and a cap on a coil over the rod.
const BESIDE_A_POST: &str = "    let pin = move(cylinder(13mm, 34mm, z), -60mm, -50mm, 4mm);
    let foot = move(box(78mm, 70mm, 4mm), -72mm, -62mm, 0mm);
    let stand = fuse(foot, move(box(8mm, 24mm, 32mm), -32mm, -62mm, 4mm), pin);
    let bore = move(cylinder(13.6mm, 5mm, z), -60mm, -50mm, 36mm);
    let cap = cut(move(box(48mm, 24mm, 4mm), -72mm, -62mm, 36mm), bore);
    glue(provide(base.stand, Seat { d: 1mm }, move(m, 2mm, 4mm, 0mm)), provide(stand.base, Seat { d: 1mm }, move(m, 2mm, 4mm, 4mm)));
    glue(provide(stand.deck, Seat { d: 1mm }, move(m, -28mm, -50mm, 36mm)), provide(cap.deck, Seat { d: 1mm }, move(m, -28mm, -50mm, 36mm)));
    spring(provide(stand.seat, Seat { d: 18mm }, pin), provide(cap.seat, Seat { d: 18mm }, bore),
           compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(provide(stand.rod, Seat { d: 13mm }, pin), 0.7mm));
";

// Value: protects=a part that overlaps another one where it stands is told so, both by name, and no way with
// turns or bends is looked for: one whose bore is 0.4 mm too small for its post is judged at no more poses
// than its straight ways need; beside it a ring that is only caught under a head is still looked for, and
// what the collision check lets pass is no overlap; fails_when=such a part is followed along ways that end
// in the other one (36 000 poses, 46 s instead of 1.2 s), or the message blames a work limit; why_new=#572;
// seam=the counts of `DATUM_ASSEMBLY_PROFILE`; no_claim=how long it takes.
#[test]
fn a_part_that_collides_where_it_stands_is_not_searched_for_a_way() {
    let both =
        "`base` (part #0) and `lid` (part #1) collide where they stand in the finished assembly";
    let (order, judged, _) = poses_judged(&on_a_post(9.6, "", ""));
    let expected = format!("NO-ORDER: no insertion order: parts #1 are trapped; proven: {both}");
    assert_eq!(order, expected);
    assert!(judged < 2_000, "{judged} poses");

    let ring = "    let ring = cut(move(cylinder(16mm, 5mm, z), 90mm, 20mm, 8mm), move(cylinder(10.6mm, 7mm, z), 90mm, 20mm, 7mm));
    let under = move(m, 96.6mm, 20mm, 8mm);
    glue(provide(base.ring, Seat { d: 1mm }, under), provide(ring.base, Seat { d: 1mm }, under));
";
    let (order, ..) = poses_judged(&on_a_post(9.6, ring, ", ring"));
    assert!(order.contains("parts #1, #2 are trapped"), "{order}");
    assert!(order.contains("a path with turns"), "{order}");
    assert!(order.ends_with(both), "{order}");

    let (code, order, _) = assembly(&on_a_post(9.6, BESIDE_A_POST, ", stand, cap"), "lid");
    assert_eq!(code, Some(1), "{order}");
    let expected = format!("`lid` (part #1) finds no way in; proven: {both}");
    assert!(order.ends_with(&expected), "{order}");

    // (The rear wall is 0.8 mm³ deep in a lid that has to be shifted off it to come past its lip: 1 mm³ is
    // allowed.)
    let boss = "lip, move(box(10mm, 1.108mm, 10mm), 15mm, -1.1mm, 7mm));";
    let pressed = lipped(0.8, 0.4).replace("lip);", boss);
    assert!(pressed.contains(boss));
    let (code, order, step) = assembly(&pressed, "lid");
    assert!(code == Some(0) && order.starts_with("ORDERED: "), "{order}");
    assert!(step.contains("toward −Y into place"), "{step}");
}

// Value: protects=a part that is caught costs little beside nine others: with ten rings under the heads of
// their posts the same place is judged once, not again for every direction a ring may turn to there;
// fails_when=each turn is judged anew from its corner on (2 056 dear poses, 36 s; 126 without the search for
// turns); why_new=#572; seam=the counts of `DATUM_ASSEMBLY_PROFILE`; no_claim=how long it takes (what all
// parts may spend together: the tests of `insertion/aside.rs`).
#[test]
fn ten_caught_parts_are_searched_for_little_more() {
    let mut base = "move(box(400mm, 40mm, 8mm), 0mm, 0mm, -8mm)".to_string();
    let (mut parts, mut names) = (String::new(), String::new());
    for i in 0..10 {
        let x = 20 + 40 * i;
        base += &format!(
            ", move(cylinder(10mm, 50.5mm, z), {x}mm, 20mm, -0.5mm), move(cylinder(18mm, 6mm, z), {x}mm, 20mm, 50mm)"
        );
        parts += &format!(
            "    let ring_{i} = cut(move(cylinder(24mm, 8mm, z), {x}mm, 20mm, 0mm), move(cylinder(10.6mm, 10mm, z), {x}mm, 20mm, -1mm));
    let on_{i} = move(cylinder(1mm, 1mm, z), {x}mm, 28.5mm, 0mm);
    glue(provide(base.ring_{i}, Seat {{ d: 1mm }}, on_{i}), provide(ring_{i}.base, Seat {{ d: 1mm }}, on_{i}));
"
        );
        names += &format!(", ring_{i}");
    }
    let source = format!(
        "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let z = datum_z();
    let base = fuse({base});
{parts}    emit assembly(base{names});
}}
"
    );
    let (order, _, dear) = poses_judged(&source);
    assert!(order.starts_with("NO-ORDER: "), "{order}");
    assert!(dear < 1_000, "{dear} dear poses");
}

/// So many cubes glued in channels of their own, each 0.3 mm wider on both sides, under a roof that ends after
/// 125 mm; the channel ends after 136 mm. On the far end of the base sits a ball with a fine mesh.
fn in_channels(cubes: usize) -> String {
    let (mut channels, mut parts, mut names) = (Vec::new(), String::new(), String::new());
    for i in 0..cubes {
        let y = 4 + 16 * i;
        for (from, high) in [("-0.3mm", "10.3mm"), ("125mm", "17mm")] {
            channels.push(format!(
                "move(box(136mm - {from}, 10.6mm, {high}), {from}, {y}mm - 0.3mm, 0mm)"
            ));
        }
        parts += &format!(
            "    let cube_{i} = move(box(10mm, 10mm, 10mm), 0mm, {y}mm, 0mm);
    let on_{i} = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm + {y}mm, 0mm);
    glue(provide(base.cube_{i}, Seat {{ d: 1mm }}, on_{i}), provide(cube_{i}.base, Seat {{ d: 1mm }}, on_{i}));
"
        );
        names += &format!(", cube_{i}");
    }
    let (wide, channels) = (16 * cubes + 2, channels.join(", "));
    format!(
        "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let block = move(box(144mm, {wide}mm, 22mm), -4mm, 0mm, -6mm);
    let ball = move(sphere(40mm), 158mm, {wide}mm / 2.0, 0mm);
    let base = fuse(cut(block, fuse({channels})), ball);
{parts}    emit assembly(base{names});
}}
"
    )
}

// Value: protects=a way is found however fine the mesh of a body is that it is judged against: each of three
// cubes slides 125.5 mm on under its roof and is lifted out, beside a ball of 20 000 triangles that none of
// them comes near; fails_when=a share of the work is smaller than one sweep and is lost with it, or a pose is
// priced by triangles that are nowhere near it (none found, "ended at its limit of work"); why_new=#572 gave the
// stuck parts one limit; seam=none; no_claim=how long it takes.
#[test]
fn a_fine_mesh_elsewhere_does_not_use_up_the_search() {
    let (code, order, step) = assembly(&in_channels(3), "cube_1");
    assert!(code == Some(0) && order.starts_with("ORDERED: "), "{order}");
    let length = last_leg(&step);
    assert!((125.0..=126.0).contains(&length), "{step}");
}
