//! Helical gears that slide on their pins turn as their teeth lead them: which teeth a train needs then.

use datum_core::assembly::build_graph;
use datum_core::discharge::Status;
use datum_core::gear_drive::meshing::Teeth;
use datum_core::motion_check::check_motion;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// Three axes on X, 21.1 mm apart: 24 teeth that turn 27.5 deg either way, on them 18 teeth of the same width that are one
/// piece with 18 straight ones above, on these 24 straight ones. All lie on collars below bars of the plate: the middle
/// part has `lift` mm of way up, the others 0.1 mm.
struct Train {
    lift: f64,
    /// The helix angle (deg) of the lower pair, right on the first gear.
    helix: f64,
    /// Whether the straight gear of the middle part lacks the teeth at 50 deg to either side of the line to its mate.
    sector: bool,
}

impl Train {
    fn teeth(&self) -> Vec<Teeth> {
        let Train {
            lift,
            helix,
            sector,
        } = self;
        let bar = |x: f64, z: f64| {
            format!(
                "move(box(4mm, 3mm, {}mm), {}mm, 17mm, -4mm), move(box(4mm, 23mm, 2mm), {}mm, -3mm, {z}mm)",
                z + 6.0,
                x - 2.0,
                x - 2.0
            )
        };
        let pin = |x: f64, low: f64| {
            format!(
                "move(cylinder(5mm, 17mm, z), {x}mm, 0mm, -2mm), move(cylinder(8mm, {}mm, z), {x}mm, 0mm, -2mm)",
                low + 2.0
            )
        };
        let hole = |x: f64| format!("move(cylinder(5.6mm, 30mm, z), {x}mm, 0mm, -5mm)");
        let lacks = |turn: f64| {
            format!("rotate(move(box(6mm, 3.4mm, 8mm), 7.6mm, -1.7mm, 5mm), 0, 0, 1, {turn}deg)")
        };
        let straight = match sector {
            // (Its teeth stand at 10, 30, 50 deg.)
            true => format!(
                "cut(cut(upper, move({}, 21.1mm, 0mm, 0mm)), move({}, 21.1mm, 0mm, 0mm))",
                lacks(50.0),
                lacks(-50.0)
            ),
            false => "upper".to_string(),
        };
        let gear = |teeth: u32, helix: f64| match helix == 0.0 {
            true => format!("spur_gear(1mm, {teeth}, 20deg, 4mm)"),
            false => format!("helical_gear(1mm, {teeth}, 20deg, 4mm, {helix}deg)"),
        };
        let source = format!(
            "struct Seat {{ d: Length }}\n\
             fn main() {{ process fdm; let z = datum_z();\n    \
             let pin_a = cylinder(5mm, 10mm, z); let pin_b = move(cylinder(5mm, 10mm, z), 21.1mm, 0mm, 0mm);\n    \
             let pin_c = move(cylinder(5mm, 10mm, z), 42.2mm, 0mm, 0mm);\n    \
             let plate = fuse(move(box(90mm, 40mm, 2mm), -20mm, -20mm, -4mm), {}, {}, {}, {}, {}, {});\n    \
             let first = {};\n    \
             let lower = move(rotate({}, 0, 0, 1, 10deg), 21.1mm, 0mm, 0mm);\n    \
             let upper = move(rotate(spur_gear(1mm, 18, 20deg, 4mm), 0, 0, 1, 10deg), 21.1mm, 0mm, 6mm);\n    \
             let last = move(spur_gear(1mm, 24, 20deg, 4mm), 42.2mm, 0mm, 6mm);\n    \
             let a = cut(first, {});\n    \
             let b = cut(fuse(lower, {straight}, move(cylinder(12mm, 3mm, z), 21.1mm, 0mm, 3.5mm)), {});\n    \
             let c = cut(last, {});\n    \
             pivot(provide(plate.a, Seat {{ d: 5mm }}, pin_a), provide(a.bore, Seat {{ d: 5.6mm }}, pin_a), -27.5deg, 27.5deg);\n    \
             pivot(provide(plate.b, Seat {{ d: 5mm }}, pin_b), provide(b.bore, Seat {{ d: 5.6mm }}, pin_b));\n    \
             pivot(provide(plate.c, Seat {{ d: 5mm }}, pin_c), provide(c.bore, Seat {{ d: 5.6mm }}, pin_c));\n    \
             gear_drive(first, lower); gear_drive(upper, last);\n    emit assembly(plate, a, b, c); }}\n",
            pin(0.0, 0.0),
            pin(21.1, 0.0),
            pin(42.2, 6.0),
            bar(0.0, 4.1),
            bar(21.1, 10.0 + lift),
            bar(42.2, 10.1),
            gear(24, *helix),
            gear(18, -helix),
            hole(0.0),
            hole(21.1),
            hole(42.2),
        );
        let result = compile(&source);
        assert!(result.accepted(), "{:#?}\n{source}", result.diagnostics);
        let design = result.design.expect("a design");
        let graph = build_graph(&design);
        let report = check_motion(&design, &graph, &mut OcctBackend::new());
        for t in &report.teeth {
            println!("{:?} {}", t.status, t.detail);
        }
        report.teeth
    }

    /// Of the two pairs.
    fn stand(&self) -> [Status; 2] {
        let teeth = self.teeth();
        [teeth[0].status, teeth[1].status]
    }
}

/// Which of the two pairs of a train with this way up, helix angle and sector stand.
fn train(lift: f64, helix: f64, sector: bool) -> [Status; 2] {
    Train {
        lift,
        helix,
        sector,
    }
    .stand()
}

// Value: protects=the teeth that a helical gear's slide on its pin brings to a mate are asked for; fails_when=the ways of a
// train count the ranges and the play only; why_new=a sector gear on the shaft of a sliding helical gear passed;
// seam=gear_drive::meshing
// By hand: the middle part turns 27.5 * 24 / 18 = 36.7 deg, 37 with the play. The tooth at 30 deg holds on its near flank,
// 5 deg before its middle, until this is 14.5 deg past the line between the axes (tips at 10 mm): at 39.5 deg only the one
// at 50 deg is left. A way of 1 mm turns the part by tan 20 deg / 9 mm = 2.32 deg: with 0.1 mm more of the first gear 0.5 mm
// leave it at 38.4 deg (the first test below), 2 mm bring it to 41.9 deg (the second one).
#[test]
fn a_helical_gear_that_slides_a_short_way_turns_its_shaft_within_its_teeth() {
    assert_eq!(train(0.5, 20.0, true), [Status::Pass; 2]);
}

#[test]
fn a_helical_gear_that_slides_turns_its_shaft_so_much_farther() {
    assert_eq!(
        train(2.0, 20.0, true),
        [Status::Pass, Status::Indeterminate]
    );
}

#[test]
fn straight_teeth_that_slide_do_not_turn_their_shaft() {
    assert_eq!(train(2.0, 0.0, true), [Status::Pass; 2]);
}

#[test]
fn a_gear_with_all_its_teeth_may_be_turned_as_far_as_a_slide_leads_it() {
    assert_eq!(train(2.0, 20.0, false), [Status::Pass; 2]);
}
