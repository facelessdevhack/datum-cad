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
    let pump = reference(fuse(blk(0mm, 39.8mm, 10mm, 25mm, 45mm), blk(9mm, 20mm, 1.8mm, 20mm, 26mm),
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
// 2 mm (41.8 mm: NO-ORDER, `place(pump);`), or a length is believed without a sweep; why_new=#501;
// seam=none; no_claim=which way it turns.
#[test]
fn a_part_turns_aside_where_its_groove_ends() {
    slides_in(&pump(32.5), (31.0, 32.7), "moving down (−Z), then ");
    assert_eq!(assembly(&pump(32.5), "pump").0, Some(0));
    let (code, order, _) = assembly(&pump(29.8), "pump");
    assert!(
        code == Some(1) && order.starts_with("NO-ORDER: "),
        "{order}"
    );
    assert!(
        order.contains("without finding a way out") || order.contains("found no way out"),
        "{order}"
    );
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
    let body = turned(fuse(blk(0mm, 39.8mm, 10mm, 25mm, 45mm), blk(9mm, 20mm, 1.8mm, 20mm, 26mm),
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
        assert!(
            code == Some(1) && order.starts_with("NO-ORDER: "),
            "{turned}: {order}"
        );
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
    assert!(
        code == Some(1) && order.starts_with("NO-ORDER: "),
        "{order}"
    );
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
// there is no way; fails_when=a way shorter than 1 mm is taken for play (NO-ORDER); why_new=#461; seam=none.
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
    assert!(
        code == Some(1) && order.starts_with("NO-ORDER: "),
        "{order}"
    );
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
