//! What `datum verify` says of a machine that moves: where it stood when it was measured, and which
//! motions it did not check. Requires the default `occt` feature.
#![cfg(feature = "occt")]

use std::process::Command;

const STAGE: &str = "struct Way { d: Length }
fn along(d: Length) -> Solid { return rotate(cylinder(d, 10mm, datum_z()), 0, 1, 0, 90deg); }
fn stage(at: Length) -> Part {
    let base = fuse(move(box(60mm, 60mm, 2mm), -30mm, -30mm, -10mm), move(box(2mm, 10mm, 20mm), -6mm, -5mm, -8mm));
    let car = move(box(4mm, 4mm, 4mm), -2mm, -2mm, -6mm);
    rail(provide(base.x, Way { d: 2.4mm }, along(2.4mm)), provide(car.x, Way { d: 2mm }, along(2mm)), 0mm, 10mm, at);
    obligation(clearance(base, car) >= 1mm, fdm);
    return assembly(base, car);
}
";

fn verify(source: &str) -> String {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("machine.datum");
    std::fs::write(&file, source).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["verify", file.to_str().unwrap()])
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .unwrap();
    String::from_utf8(output.stdout).unwrap() + &String::from_utf8_lossy(&output.stderr)
}

fn clearances(text: &str) -> Vec<&str> {
    let lines: Vec<&str> = text
        .lines()
        .filter(|l| l.contains("clearance(") && l.contains("[fdm]"))
        .collect();
    assert!(!lines.is_empty(), "{text}");
    lines
}

// Value: protects=each clearance says where its own machine stood, also when one function made two of them, and verify names every motion it did not check; fails_when=both results name the first machine's position, or the motion goes unmentioned; why_new=verify said nothing of positions; seam=position::say_where_measured and motions_text; no_claim=none
#[test]
fn each_clearance_names_the_position_of_its_own_machine() {
    let text = verify(&format!(
        "{STAGE}fn main() {{ process fdm; emit stage(0mm); emit stage(5mm); }}"
    ));
    let lines = clearances(&text);
    assert_eq!(lines.len(), 2, "{text}");
    assert!(
        lines[0].ends_with("; as built, with rail #0 at 0.000mm"),
        "{}",
        lines[0]
    );
    assert!(
        lines[1].ends_with("; as built, with rail #1 at 5.000mm"),
        "{}",
        lines[1]
    );
    assert!(
        text.contains("NOT CHECKED: the motion of rail #0 from 0.000mm to 10.000mm, rail #1 from 0.000mm to 10.000mm."),
        "{text}"
    );
}

// Value: protects=a built turn is told as the source counts it, past half a turn too; fails_when=the angle read off the frames, within 180 degrees, is printed; why_new=as above; seam=as_declared; no_claim=none
#[test]
fn a_built_turn_past_half_a_turn_is_told_as_declared() {
    for (range, at) in [
        ("0deg, 270deg", 225),
        ("0deg, 360deg", 270),
        ("-300deg, 0deg", -225),
        ("1080deg, 1350deg", 1305),
        ("-2000deg, -1700deg", -1990),
    ] {
        let text = verify(&format!(
            "struct Pin {{ d: Length }}
             fn main() {{
                 process fdm;
                 let post = fuse(move(box(20mm, 20mm, 4mm), -10mm, -10mm, 0mm), cylinder(8mm, 14mm, datum_z()));
                 let arm = cut(move(box(60mm, 10mm, 6mm), -8mm, -5mm, 6mm), move(cylinder(8.4mm, 8mm, datum_z()), 0mm, 0mm, 5mm));
                 pivot(provide(post.pin, Pin {{ d: 8mm }}, move(cylinder(8mm, 6mm, datum_z()), 0mm, 0mm, 6mm)),
                       provide(arm.hub, Pin {{ d: 8.4mm }}, move(cylinder(8.4mm, 6mm, datum_z()), 0mm, 0mm, 6mm)), {range}, {at}deg);
                 obligation(clearance(post, arm) >= 0.1mm, fdm);
                 emit assembly(post, arm);
             }}"
        ));
        let line = clearances(&text)[0];
        assert!(
            line.ends_with(&format!("; as built, with pivot #0 at {at}.00°")),
            "{line}"
        );
    }
}

// Value: protects=the closing line leaves out only the assembly whose springs verify sweeps itself, not a rigid one beside it; fails_when=a spring anywhere in the file silences the line; why_new=as above; seam=motions_text with spring_report::measured_at_all; no_claim=none
#[test]
fn a_spring_in_another_assembly_does_not_hide_an_unchecked_motion() {
    let sprung = include_str!("../../../examples/compression_spring_travel.datum");
    assert!(!verify(sprung).contains("NOT CHECKED: the motion"));
    let both = STAGE.to_string()
        + &sprung.replacen("process fdm;", "process fdm;\n    emit stage(0mm);", 1);
    let text = verify(&both);
    let line = text
        .lines()
        .find(|l| l.starts_with("NOT CHECKED: the motion of "));
    let line = line.unwrap_or_else(|| panic!("{text}"));
    assert_eq!(line.matches(" from ").count(), 1, "{line}");
    assert!(line.contains(" from 0.000mm to 10.000mm"), "{line}");
    // The same beside a machine whose forces settle, with a wall in the way of the stage.
    let text = verify(&format!(
        "{}struct Pin {{ d: Length }}
         fn lever() -> Part {{
             let post = fuse(move(box(20mm, 20mm, 4mm), -10mm, -10mm, 0mm), cylinder(8mm, 14mm, datum_z()));
             let arm = cut(move(box(60mm, 10mm, 6mm), -8mm, -5mm, 6mm), move(cylinder(8.4mm, 8mm, datum_z()), 0mm, 0mm, 5mm));
             pivot(provide(post.pin, Pin {{ d: 8mm }}, move(cylinder(8mm, 6mm, datum_z()), 0mm, 0mm, 6mm)),
                   provide(arm.hub, Pin {{ d: 8.4mm }}, move(cylinder(8.4mm, 6mm, datum_z()), 0mm, 0mm, 6mm)), 0deg, 5deg, 0deg);
             load(provide(arm.tip, Pin {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 50mm, 0mm, 11mm)), (0N, -10N, 0N));
             return assembly(post, arm);
         }}
         fn main() {{ process fdm; emit lever(); emit stage(0mm); }}",
        STAGE.replace("-6mm, -5mm, -8mm", "7mm, -5mm, -8mm")
    ));
    assert!(
        text.contains("motion of pivot #0 from 0.00° to 5.00°"),
        "{text}"
    );
    assert!(
        text.contains("NOT CHECKED: the motion of rail #1 from 0.000mm to 10.000mm."),
        "{text}"
    );
}

// Value: protects=a gear train that no range bounds is named like one that has a range: where it stood, and that its motion
// was not checked; fails_when=a machine that turns freely reads as one that stands; why_new=only ranges were asked;
// seam=position::moving; no_claim=none
#[test]
fn a_free_gear_train_is_named_where_it_stood() {
    let machine = |a: &str, b: &str, drive: &str| {
        verify(&format!(
            "struct Fit {{ d: Length }}
             fn pin(x: Length) -> Solid {{ return move(cylinder(5mm, 4mm, datum_z()), x, 0mm, 0mm); }}
             fn main() {{
                 process fdm;
                 let plate = fuse(move(box(60mm, 40mm, 3mm), -20mm, -20mm, -4mm), move(cylinder(5mm, 5.2mm, datum_z()), 0mm, 0mm, -1.1mm),
                     move(cylinder(5mm, 5.2mm, datum_z()), 21.1mm, 0mm, -1.1mm));
                 let a = cut(spur_gear(1mm, 24, 20deg, 4mm), cylinder(5.6mm, 4mm, datum_z()));
                 let b = move(cut(rotate(spur_gear(1mm, 18, 20deg, 4mm), 0, 0, 1, 10deg), cylinder(5.6mm, 4mm, datum_z())), 21.1mm, 0mm, 0mm);
                 pivot(provide(plate.a, Fit {{ d: 5mm }}, pin(0mm)), provide(a.bore, Fit {{ d: 5.6mm }}, pin(0mm)){a});
                 pivot(provide(plate.b, Fit {{ d: 5mm }}, pin(21.1mm)), provide(b.bore, Fit {{ d: 5.6mm }}, pin(21.1mm)){b});
                 {drive}
                 obligation(clearance(a, b) >= 0.01mm, fdm);
                 emit assembly(plate, a, b);
             }}"
        ))
    };
    let meshing = "gear_drive(a, b);";
    let free = machine("", "", meshing);
    let ends = |text: &str, end: &str| {
        let line = clearances(text)[0];
        assert!(line.ends_with(end), "{line}");
    };
    ends(&free, "; as built, with pivot #0 at 0.00°");
    assert!(
        free.contains("NOT CHECKED: the motion of pivot #0 all the way round."),
        "{free}"
    );
    let ranged = machine("", ", -5deg, 30deg, 20deg", meshing);
    ends(&ranged, "; as built, with pivot #1 at 20.00°");
    assert!(
        ranged.contains("NOT CHECKED: the motion of pivot #1 from -5.00° to 30.00°."),
        "{ranged}"
    );
    // (Nothing drives a pivot alone.)
    let alone = machine("", "", "");
    assert!(
        !alone.contains("as built") && !alone.contains("NOT CHECKED: the motion"),
        "{alone}"
    );
}
