//! What a single bolt and a printed screw leave open, and where that does not matter.

use super::words::{ask, verdicts};
use crate::discharge::Status::{self, Fail, Indeterminate, Pass};

const HEAD: &str = "struct Seat { d: Length }
fn at(x: Length, y: Length, z: Length) -> Solid { return move(cylinder(1mm, 1mm, datum_z()), x, y, z); }
fn main() {
    process fdm;
";

fn bolt(a: &str, b: &str, name: &str, x: f64, y: f64) -> String {
    format!(
        "    bolt(provide({a}.{name}_a, Seat {{ d: 3mm }}, at({x}mm, {y}mm, 0mm)), \
         provide({b}.{name}_b, Seat {{ d: 3.4mm }}, at({x}mm, {y}mm, 0mm)), cap_screw(M3, 10));\n"
    )
}

/// The place `(x, y)` on `part`, `want` on `base`, and both requirements: that it is where it is
/// drawn, or within `near` at the `drive`.
fn asked(part: &str, x: f64, y: f64, drive: &str, near: &str) -> String {
    format!(
        "    let on = provide({part}.on, Seat {{ d: 1mm }}, at({x}mm, {y}mm, 0mm));\n    \
         let want = provide(base.want, Seat {{ d: 1mm }}, at({x}mm, {y}mm, 0mm));\n"
    ) + &ask(&format!("point_distance(want, on{drive}) <= {near}"))
        + &ask(&format!("frame_angle(want, on{drive}) <= 0.05deg"))
}

fn found(src: &str) -> (Vec<Status>, String) {
    let all = verdicts(src);
    let says: Vec<&str> = all.iter().map(|v| v.detail.as_str()).collect();
    (all.iter().map(|v| v.status).collect(), says.join("\n"))
}

fn plates(parts: &str, more: &str) -> String {
    let bodies: String = (parts.split(", ").enumerate())
        .map(|(k, n)| format!("    let {n} = move(box(40mm, 40mm, 1mm), 0mm, 0mm, {k}mm);\n"))
        .collect();
    format!("{HEAD}{bodies}{more}    emit assembly({parts});\n}}\n")
}

// Value: protects=a plate on one bolt may be turned, on two it may not, and three plates that hold
// each other in a triangle neither; fails_when=one bolt holds a plate, or two do not.
#[test]
fn one_bolt_lets_a_plate_turn() {
    let one = bolt("base", "plate", "p", 5.0, 0.0);
    let two = one.clone() + &bolt("base", "plate", "q", -5.0, 0.0);
    let twice = one.clone() + &bolt("base", "plate", "q", 5.0, 0.0);
    let off = asked("plate", 15.0, 0.0, "", "0.05mm");
    let on = asked("plate", 5.0, 0.0, "", "0.05mm");
    for (more, want) in [
        (one.clone() + &off, [Indeterminate; 2]),
        (twice + &off, [Indeterminate; 2]),
        (one + &on, [Pass, Indeterminate]),
        (two + &off, [Pass; 2]),
    ] {
        let (got, says) = found(&plates("base, plate", &more));
        assert_eq!(got, want, "{more}\n{says}");
        assert_eq!(
            got.contains(&Indeterminate),
            says.contains("bolted `p_a` / `p_b`"),
            "{says}"
        );
    }
    let ring = |x: f64| {
        bolt("base", "plate", "p", 5.0, 0.0)
            + &bolt("plate", "lid", "q", x, 9.0)
            + &bolt("lid", "base", "r", -5.0, 0.0)
            + &asked("lid", 15.0, 0.0, "", "0.05mm")
    };
    assert_eq!(found(&plates("base, plate, lid", &ring(0.0))).0, [Pass; 2]);
    let row = bolt("base", "plate", "p", 5.0, 0.0)
        + &bolt("plate", "lid", "q", 0.0, 9.0)
        + &asked("lid", 15.0, 0.0, "", "0.05mm");
    let (got, says) = found(&plates("base, plate, lid", &row));
    assert_eq!(got, [Indeterminate; 2], "{says}");
}

/// A part screwed up into `under`: a thread, a shank of 20 mm below it and a head.
fn screwed(name: &str, under: &str, turning: &str) -> String {
    format!(
        "    let hole = printed_thread_hole(12mm, 1.75mm, 12mm);\n    \
         let {under} = cut(move(box(60mm, 60mm, 20mm), 0mm, 0mm, 0mm), hole);\n    \
         let th = printed_thread(12mm, 1.75mm, 10mm);\n    \
         let {name} = fuse(th, move(cylinder(8mm, 20mm, datum_z()), 0mm, 0mm, 0mm - 20mm));\n    \
         screw(hole, th{turning});\n"
    )
}

// Value: protects=a place on a screwed part, and on what is glued to it, is not known, but on its
// axis; fails_when=a screwed part counts as turned the way it is drawn.
#[test]
fn how_far_a_screw_is_turned_is_not_known() {
    let glued = "    let lever = move(box(40mm, 6mm, 2mm), 10mm, 0mm, 0mm - 22mm);\n    \
                 glue(provide(knob.end, Seat { d: 1mm }, at(0mm, 0mm, 0mm - 20mm)), \
                 provide(lever.top, Seat { d: 1mm }, at(0mm, 0mm, 0mm - 20mm)));\n";
    for (part, x, want) in [
        ("lever", 15.0, [Indeterminate; 2]),
        ("knob", 3.0, [Indeterminate; 2]),
        ("lever", 0.0, [Pass, Indeterminate]),
    ] {
        let src = HEAD.to_string()
            + &screwed("knob", "base", "")
            + glued
            + &asked(part, x, 0.0, "", "0.05mm")
            + "    emit assembly(base, knob, lever);\n}\n";
        let (got, says) = found(&src);
        assert_eq!(got, want, "{part} {x}: {says}");
        assert!(says.contains("printed screw"), "{says}");
    }
}

// Value: protects=a crank on a screwed pin stands where its joint says, whatever the pin's turn, and
// the pin itself does not; fails_when=a pin makes every crank on it undecided, or passes itself.
#[test]
fn a_crank_on_a_screwed_pin_counts_from_the_drawing() {
    let turned = 2.0 * 20.0 * 15.0_f64.to_radians().sin();
    for (part, near, want) in [
        ("crank", turned + 0.001, [Pass, Fail]),
        ("crank", turned - 0.001, [Fail, Fail]),
        ("pin", 100.0, [Indeterminate; 2]),
    ] {
        let src = HEAD.to_string()
            + &screwed("pin", "base", "")
            + "    let crank = move(box(60mm, 6mm, 2mm), 10mm, 0mm, 0mm - 12mm);\n    \
               let one = provide(pin.shank, Seat { d: 8mm }, at(0mm, 0mm, 0mm - 12mm));\n    \
               let two = provide(crank.bore, Seat { d: 8.4mm }, at(0mm, 0mm, 0mm - 12mm));\n    \
               pivot(one, two, 0deg, 60deg);\n"
            + &asked(
                part,
                20.0,
                0.0,
                ", (one, two, 30deg)",
                &format!("{near:.6}mm"),
            )
            + "    emit assembly(base, pin, crank);\n}\n";
        let (got, says) = found(&src);
        assert_eq!(got, want, "{part} {near}: {says}");
    }
}

// Value: protects=an arm that is screwed onto a driven shaft stands anywhere, whichever of the two
// is said to turn; fails_when=the shaft counts as a pin and the arm passes.
#[test]
fn an_arm_screwed_onto_a_driven_shaft_is_not_known() {
    for turning in ["", ", turning(hole)", ", turning(hole, th)"] {
        let src = HEAD.to_string()
            + "    let base = move(box(60mm, 60mm, 4mm), 0mm, 0mm, 0mm - 12mm);\n"
            + &screwed("shaft", "arm", turning)
            + "    let two = provide(base.bore, Seat { d: 8.4mm }, at(0mm, 0mm, 0mm - 12mm));\n    \
               let one = provide(shaft.shank, Seat { d: 8mm }, at(0mm, 0mm, 0mm - 12mm));\n    \
               pivot(one, two, 0deg, 60deg);\n"
            + &asked("arm", 20.0, 0.0, ", (one, two, 30deg)", "100mm")
            + "    emit assembly(base, shaft, arm);\n}\n";
        let (got, says) = found(&src);
        assert_eq!(got, [Indeterminate; 2], "{turning}: {says}");
        assert!(says.contains("printed screw"), "{says}");
    }
}

// Value: protects=a linkage whose coupler hangs on one bolt is not decided, on two it is;
// fails_when=the loop is closed with the bolted part as drawn.
#[test]
fn a_loop_through_one_bolt_is_not_known() {
    let second =
        "    bolt(provide(plate.s, Seat { d: 3mm }, c), provide(ear.s, Seat { d: 3.4mm }, c), \
                  cap_screw(M3, 10));\n";
    let first =
        "    bolt(provide(plate.r, Seat { d: 3mm }, h), provide(ear.r, Seat { d: 3.4mm }, h), \
                 cap_screw(M3, 10));\n";
    for (more, want) in [("", Indeterminate), (second, Pass)] {
        let src = super::words::with_sides(80.0, &ask("frame_angle(start, c_on) <= 0.05deg"))
            // The far pin is on an ear of its own.
            .replace("provide(plate.b_b,", "provide(ear.b_b,")
            .replace("    let c_on", &format!("{first}{more}    let c_on"))
            .replace(
                "    let one =",
                "    let ear = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 7mm);\n    let one =",
            )
            .replace("crank, plate, rocker)", "crank, plate, rocker, ear)");
        let (got, says) = found(&src);
        assert_eq!(got, [want], "{says}");
    }
}

// Value: protects=a plunger that a spring holds up is not said to stand where a joint could put it;
// fails_when=a stated position is taken for the settled one, and the wrong one passes.
#[test]
fn what_a_spring_holds_is_not_judged_on_the_joints() {
    let src = include_str!("../../../../../examples/spring_plunger.datum");
    let end = "    return assembly(base, moving, cap);";
    assert!(src.contains(end));
    for (z, drive) in [(0, ", (g, c, 0mm)"), (3, ", (g, c, 3mm)"), (3, "")] {
        let at = |z| format!("move(cylinder(1mm, 1mm, datum_z()), 40mm, 12mm, {z}mm)");
        let more = format!(
            "    let want = provide(base.want, Seat {{ d: 1mm }}, {});\n    \
             let on = provide(moving.on, Seat {{ d: 1mm }}, {});\n",
            at(32 + z),
            at(0)
        ) + &ask(&format!("point_distance(want, on{drive}) <= 0.05mm"));
        let all = verdicts(&src.replace(end, &(more + end)));
        let v = all.last().expect("a verdict");
        assert_eq!(v.status, Indeterminate, "{v:?}");
        assert!(v.detail.contains("springs, stops or loads"), "{v:?}");
    }
}

// Value: protects=what each connector holds without a proof that runs elsewhere;
// fails_when=one that the built geometry has to show counts as held here.
#[test]
fn each_connector_holds_only_what_it_holds_by_itself() {
    use crate::ir::ConnectorKind as K;
    let table = [
        // Bonded, clamped or locked.
        (K::Glued, "Tx Ty Tz Rx Ry Rz"),
        (K::Attach, "Tx Ty Tz Rx Ry Rz"),
        (K::PanelMount, "Tx Ty Tz Rx Ry Rz"),
        (K::Bayonet { lock_angle: 1.0 }, "Tx Ty Tz Rx Ry Rz"),
        // The turn about its own line is nobody's.
        (K::Bolted { fastener: 0 }, "Tx Ty Tz Rx Ry"),
        (
            K::BoltedWithWasher {
                fastener: 0,
                washer: 1,
            },
            "Tx Ty Tz Rx Ry",
        ),
        (K::Screw { screw: 0 }, "Tx Ty Tz Rx Ry"),
        (K::Coaxial, "Tx Ty Rx Ry"),
        (K::FaceMate, "Tz Rx Ry"),
        // Lift and spin of a nest, the way out of a dovetail: `E0366`.
        (K::Nested, "Tx Ty Rx Ry"),
        (K::Dovetail { dovetail: 0 }, "Tx Ty Rx Ry Rz"),
        // Held in only if their geometry is proven to.
        (K::Ball { joint: 0 }, ""),
        (K::Hinge { joint: 0 }, ""),
        (K::Peg { joint: 0 }, ""),
        (K::Lock { joint: 0 }, ""),
        // A gear turns with the other one, a link stands where its chain is.
        (K::GearMesh, ""),
        (K::Ride { ride: 0, link: 0 }, ""),
        // Joints are followed.
        (K::Pivot { joint: 0 }, ""),
        (K::Slide { joint: 0 }, ""),
        (K::Rail { joint: 0 }, ""),
        (K::PathRail { joint: 0 }, ""),
        (K::Rest { joint: 0 }, ""),
        (K::Flexure { joint: 0 }, ""),
    ];
    for (kind, want) in table {
        let held = super::super::holds::held(kind);
        let got: Vec<String> = (crate::ir::Dof::ALL.into_iter())
            .filter(|d| held.contains(*d))
            .map(|d| format!("{d:?}"))
            .collect();
        assert_eq!(got.join(" "), want, "{kind:?}");
    }
}

// Value: protects=a disc in a nest may turn and come out, one that is glued in may not, and a nest
// with a bolt beside it holds; fails_when=a nest counts as holding what is proven on its geometry.
#[test]
fn a_nest_holds_no_turn() {
    let nest = |kind: &str| {
        format!(
            "    {kind}(provide(base.pocket, Seat {{ d: 20mm }}, at(0mm, 0mm, 0mm)), \
             provide(disc.seat, Seat {{ d: 20mm }}, at(0mm, 0mm, 0mm)));\n"
        )
    };
    let on = asked("disc", 5.0, 0.0, "", "0.05mm");
    for (more, want) in [
        (nest("nest"), Indeterminate),
        (nest("glue"), Pass),
        (nest("nest") + &bolt("base", "disc", "p", 5.0, 0.0), Pass),
    ] {
        let (got, says) = found(&plates("base, disc", &(more + &on)));
        assert_eq!(got, [want; 2], "{says}");
        let named = says.contains("the form-fit nest `pocket` / `seat` does not hold");
        assert_eq!(named, want == Indeterminate, "{says}");
    }
}
