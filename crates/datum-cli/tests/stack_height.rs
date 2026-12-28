//! Bolted plates without locators (#148, #496): where `datum` puts them.
#![cfg(feature = "occt")]

use std::process::Command;

/// Two plates to stack are `6mm` thick and `40mm` wide, with an `8mm` bore.
const BORED: &str = "let bored = bore_hole(cylinder(40mm, 6mm, datum_z()), 8mm, datum_z());";
const PLAIN: &str = "let body = bore_hole(cylinder(40mm, 6mm, datum_z()), 8mm, datum_z());";
const NOTCH: &str = "move(box(6mm, 6mm, 8mm), 17mm, -3mm, -1mm)";

/// The assembly of the plates `makes` (each the body of a builder), bolted one on the next.
fn design(makes: &[String], more: &str) -> String {
    let bolts: Vec<[usize; 2]> = (1..makes.len()).map(|i| [i - 1, i]).collect();
    machine(makes, &bolts, more, "assembly(#)")
}

/// The same with these pairs bolted. `whole` is what is emitted, `#` in it the names of the plates.
fn machine(makes: &[String], bolts: &[[usize; 2]], more: &str, whole: &str) -> String {
    let mut out = String::from("struct Bore { d: Length, fit: FitClass }\n");
    for (i, make) in makes.iter().enumerate() {
        out.push_str(&format!(
            "fn make_{i}() -> Solid {{ {make}\n\
             provide(body.inner, Bore {{ d: 8.0mm, fit: H12 }});\n\
             provide(body.left, Bore {{ d: 8.0mm, fit: H12 }});\n\
             provide(body.tip, Bore {{ d: 8.0mm, fit: H12 }}, \
             move(cylinder(1mm, 0.1mm, datum_z()), 0mm, 0mm, 6mm));\n\
             provide(body.side, Bore {{ d: 8.0mm, fit: H12 }}, \
             move(cylinder(1mm, 0.1mm, datum_z()), 10mm, 0mm, 6mm));\n\
             return body; }}\n"
        ));
    }
    out.push_str("fn m() -> Part {\n");
    let names: Vec<String> = (0..makes.len()).map(|i| format!("p{i}")).collect();
    for (i, name) in names.iter().enumerate() {
        out.push_str(&format!("let {name} = make_{i}();\n"));
    }
    for [a, b] in bolts {
        for side in ["inner", "left"] {
            out.push_str(&format!(
                "bolt(p{a}.{side}, p{b}.{side}, cap_screw(M8, 40));\n"
            ));
        }
    }
    out.push_str(more);
    let whole = whole.replace('#', &names.join(", "));
    out.push_str(&format!(
        "return {whole}; }}\nfn main() {{ process cnc_mill; emit m(); }}\n"
    ));
    out
}

struct Run {
    code: Option<i32>,
    said: String,
}

fn datum(name: &str, source: &str, args: &[&str]) -> (Run, std::path::PathBuf) {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("stack_{name}"));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("m.datum"), source).unwrap();
    // (Nothing of an earlier run stands for what this one writes.)
    if args.first() != Some(&"inspect") {
        let _ = std::fs::remove_file(dir.join("m.step"));
        let _ = std::fs::remove_dir_all(dir.join("out"));
    }
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(&dir)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .unwrap();
    let said = [out.stdout, out.stderr].concat();
    let run = Run {
        code: out.status.code(),
        said: String::from_utf8_lossy(&said).into_owned(),
    };
    (run, dir)
}

/// The lowest and the highest `z` of each body of the built STEP.
fn extents(name: &str, source: &str) -> Vec<[f64; 2]> {
    let (built, _) = datum(name, source, &["build", "m.datum", "-o", "m.step"]);
    assert_eq!(built.code, Some(0), "{}", built.said);
    let (seen, _) = datum(name, source, &["inspect", "m.step"]);
    let extent = |line: &str| {
        let z = line.trim().strip_prefix("box x ")?.split(" z ").nth(1)?;
        let (foot, top) = z.split_whitespace().next()?.split_once("..")?;
        Some([foot.parse().ok()?, top.parse().ok()?])
    };
    seen.said.lines().filter_map(extent).collect()
}

/// The lowest `z` of the first `n` bodies: the plates.
fn feet(name: &str, source: &str, n: usize) -> Vec<f64> {
    let bodies = extents(name, source).into_iter().take(n);
    bodies.map(|[foot, _]| foot).collect()
}

fn stands(name: &str, makes: &[String], at: &[f64]) {
    let source = design(makes, "");
    stands_as(name, &source, at);
}

fn cut(tool: &str) -> String {
    format!("{BORED} let body = cut(bored, {tool});")
}

#[test]
fn both_forms_of_a_cut_plate_stand_on_each_other() {
    let outer = cut(NOTCH);
    stands("outer", &[outer.clone(), outer], &[0.0, 6.0]);
    let inner = format!(
        "let c = cut(cylinder(40mm, 6mm, datum_z()), {NOTCH}); \
         let body = bore_hole(c, 8mm, datum_z());"
    );
    stands("inner", &[inner.clone(), inner], &[0.0, 6.0]);
}

#[test]
fn three_labelled_plates_stand_on_each_other() {
    let label = cut("move(extrude(text_profile(\"AB\", 5mm), 2mm, datum_z()), 0mm, 12mm, 5mm)");
    stands(
        "label",
        &[label.clone(), label.clone(), label],
        &[0.0, 6.0, 12.0],
    );
}

#[test]
fn a_filleted_plate_stands_on_a_filleted_plate() {
    let filleted = format!("{BORED} let body = fillet(bored, 1mm);");
    stands("fillet", &[filleted.clone(), filleted], &[0.0, 6.0]);
}

#[test]
fn a_tab_stands_in_a_recess_and_a_full_plate_on_its_rim() {
    let recess = cut("move(cylinder(20mm, 3mm, datum_z()), 0mm, 0mm, 4mm)");
    let tab = "let body = cut(bore_hole(cylinder(16mm, 2mm, datum_z()), 8mm, datum_z()), \
               move(box(2mm, 2mm, 4mm), 7mm, -1mm, -1mm));";
    stands("tab", &[recess.clone(), tab.into()], &[0.0, 4.0]);
    stands("rim", &[recess, PLAIN.into()], &[0.0, 6.0]);
}

#[test]
fn a_boss_beside_the_bore_carries_the_plate_on_it() {
    let boss = format!(
        "{BORED} let body = fuse(bored, move(cylinder(4mm, 2mm, datum_z()), 14mm, 0mm, 6mm));"
    );
    stands("boss", &[boss, PLAIN.into()], &[0.0, 8.0]);
}

/// `make` drawn `z` mm higher.
fn raised(make: &str, z: f64) -> String {
    let flat = make.replace("let body =", "let flat =");
    format!("{flat} let body = move(flat, 0mm, 0mm, {z}mm);")
}

/// Where the plates of a machine stand that `assembly` finds nothing wrong with.
fn stands_as(name: &str, source: &str, at: &[f64]) {
    let got = feet(name, source, at.len());
    let near = got.len() == at.len() && got.iter().zip(at).all(|(a, b)| (a - b).abs() < 1e-3);
    assert!(near, "{name}: {got:?}, not {at:?}");
    let (run, _) = datum(name, source, &["assembly", "m.datum"]);
    assert!(!run.said.contains("parts collide"), "{}", run.said);
}

#[test]
fn a_plate_stands_on_the_other_wherever_it_is_drawn() {
    let notched = cut(NOTCH);
    // (In its place, inside the other one, above it: 6 mm is the top of the lower plate.)
    for (i, z) in [6.0, 4.0, 10.0].into_iter().enumerate() {
        for lower in [PLAIN, &notched] {
            let name = format!("drawn_{i}_{}", lower == PLAIN);
            let source = design(&[lower.into(), raised(PLAIN, z)], "");
            stands_as(&name, &source, &[0.0, 6.0]);
        }
    }
    // Below it, it comes to touch it from below.
    let source = design(&[notched, raised(PLAIN, -20.0)], "");
    stands_as("drawn_below", &source, &[0.0, -6.0]);
}

#[test]
fn the_order_of_bolts_and_members_changes_nothing() {
    let notched = cut(NOTCH);
    // The last one is drawn in its place.
    let plates = [notched.clone(), notched.clone(), raised(PLAIN, 12.0)];
    for (i, bolts) in [[[0, 1], [1, 2]], [[1, 2], [0, 1]], [[2, 1], [1, 0]]]
        .iter()
        .enumerate()
    {
        let source = machine(&plates, bolts, "", "assembly(#)");
        stands_as(&format!("order_{i}"), &source, &[0.0, 6.0, 12.0]);
    }
    let source = machine(&plates, &[[0, 1], [1, 2]], "", "assembly(p0, p2, p1)");
    stands_as("order_members", &source, &[0.0, 12.0, 6.0]);
    // The highest one first, all of them in their places.
    let plates = [notched.clone(), raised(&notched, 6.0), raised(PLAIN, 12.0)];
    let source = machine(&plates, &[[0, 1], [1, 2]], "", "assembly(p2, p1, p0)");
    stands_as("order_down", &source, &[12.0, 6.0, 0.0]);
}

#[test]
fn a_bolt_through_three_plates_puts_the_third_on_the_second() {
    let notched = cut(NOTCH);
    let plates = [notched.clone(), notched.clone(), notched];
    for (i, bolts) in [[[0, 1], [1, 2], [0, 2]], [[0, 2], [1, 2], [0, 1]]]
        .iter()
        .enumerate()
    {
        let source = machine(&plates, bolts, "", "assembly(#)");
        stands_as(&format!("through_{i}"), &source, &[0.0, 6.0, 12.0]);
    }
}

#[test]
fn a_plate_bolted_on_one_beside_a_higher_one_runs_into_that() {
    // 40 x 20 mm each, one on the left, a higher one on the right, and a lid over both that is bolted on the low one.
    let base = cut(NOTCH).replace("40mm", "80mm");
    let on = |x: f64, z: f64| {
        format!(
            "let body = cut(move(box(20mm, 20mm, {z}mm), {x}mm, -10mm, 0mm), \
             move(cylinder(2mm, 40mm, datum_z()), {}mm, 0mm, -1mm));",
            x + 10.0
        )
    };
    let lid = "let body = cut(move(box(60mm, 20mm, 4mm), -30mm, -10mm, 0mm), \
               move(cylinder(2mm, 40mm, datum_z()), 0mm, 0mm, -1mm));";
    let plates = [base, on(-30.0, 5.0), on(10.0, 8.0), lid.into()];
    let source = machine(&plates, &[[0, 1], [0, 2], [1, 3]], "", "assembly(#)");
    let (run, _) = datum("bridge", &source, &["assembly", "m.datum"]);
    assert_eq!(run.code, Some(1), "{}", run.said);
    assert!(run.said.contains("colliding part"), "{}", run.said);
}

#[test]
fn a_group_that_is_moved_or_turned_has_its_plates_on_each_other() {
    let notched = cut(NOTCH);
    let pair = [notched.clone(), notched.clone()];
    let source = machine(&pair, &[[0, 1]], "", "move(union(#), 0mm, 0mm, 10mm)");
    stands_as("group_moved", &source, &[10.0, 16.0]);
    // (Turned upside down about the X axis.)
    let source = machine(&pair, &[[0, 1]], "", "rotate(union(#), 1, 0, 0, 180deg)");
    stands_as("group_turned", &source, &[-6.0, -12.0]);
    // Such a group in another one.
    let three = [notched.clone(), notched.clone(), notched];
    let inner = "let inner = move(union(p0, p1), 0mm, 0mm, 2mm);\n\
                 bolt(provide(inner.on, Bore { d: 8.0mm, fit: H12 }), p2.tip, cap_screw(M8, 40));\n";
    let inner = inner.replace("p2.tip", "provide(p2.under, Bore { d: 8.0mm, fit: H12 })");
    let source = machine(
        &three,
        &[[0, 1]],
        &inner,
        "move(union(inner, p2), 0mm, 0mm, 1mm)",
    );
    stands_as("group_in_group", &source, &[3.0, 9.0, 15.0]);
}

/// The top of this plate is a slope of so many degrees.
fn sloped(degrees: f64) -> String {
    cut(&format!(
        "move(rotate(box(80mm, 80mm, 20mm), 0, 1, 0, {degrees}deg), -40mm, -40mm, 5mm)"
    ))
}

#[test]
fn a_plate_that_rests_on_no_flat_face_has_no_place() {
    let ask = "obligation(point_distance(p0.tip, p1.tip) <= 7mm, cnc_mill);\n";
    // (With a requirement about the place, and with none at all.)
    for (name, slope, ask) in [
        ("slope", 3.0, ask),
        ("slope_bare", 3.0, ""),
        ("edge", 1.0, ""),
    ] {
        let source = design(&[sloped(slope), PLAIN.into()], ask);
        let commands: [(&[&str], i32, &str); 4] = [
            (&["check", "m.datum"], 0, "W0370"),
            (&["verify", "m.datum"], 3, "E0369"),
            (&["assembly", "m.datum"], 3, "E0369"),
            (&["build", "m.datum", "-o", "m.step"], 1, "E0369"),
        ];
        for (args, code, says) in commands {
            let (run, dir) = datum(name, &source, args);
            assert_eq!(run.code, Some(code), "{name} {args:?}: {}", run.said);
            for part in [says, "`p1`", "locator"] {
                assert!(run.said.contains(part), "{name} {args:?}: {}", run.said);
            }
            assert!(!dir.join("m.step").exists());
        }
    }
}

#[test]
fn what_does_not_depend_on_an_unknown_place_is_decided() {
    let plates = [sloped(3.0), PLAIN.to_string()];
    let requires = |what: &str| design(&plates, &format!("obligation({what}, cnc_mill);\n"));
    // (The two markers are 10 mm apart, on one plate, whether that has a place or not.)
    for what in [
        "point_distance(p0.tip, p0.side) <= 5mm",
        "point_distance(p1.tip, p1.side) <= 5mm",
        "volume(p0) <= 100",
    ] {
        let (run, _) = datum("decided", &requires(what), &["verify", "m.datum"]);
        assert_eq!(run.code, Some(1), "{what}: {}", run.said);
    }
    let (run, _) = datum(
        "undecided",
        &requires("clearance(p0, p1) <= 5mm"),
        &["verify", "m.datum"],
    );
    assert_eq!(run.code, Some(3), "{}", run.said);
}

#[test]
fn a_fault_beside_a_part_without_a_place_is_found() {
    let block = |x: f64| format!("let body = move(box(10mm, 10mm, 6mm), {x}mm, 0mm, 0mm);");
    // A block that nothing holds, and two bolted on the ground that stand in each other.
    let loose = [sloped(3.0), PLAIN.into(), block(100.0)];
    let into = "let body = cut(move(box(10mm, 10mm, 6mm), 5mm, 5mm, -6mm), \
                move(box(1mm, 1mm, 1mm), 5mm, 5mm, -6mm));";
    let colliding = [sloped(3.0), PLAIN.into(), into.into(), into.into()];
    let finds = |says: &str, plates: &[String], bolts: &[[usize; 2]]| {
        let source = machine(plates, bolts, "", "assembly(#)");
        let (run, _) = datum(says, &source, &["assembly", "m.datum"]);
        assert_eq!(run.code, Some(1), "{}", run.said);
        assert!(run.said.contains(says), "{}", run.said);
        assert!(run.said.contains("E0369"), "{}", run.said);
    };
    finds("loose", &loose, &[[0, 1]]);
    finds("colliding", &colliding, &[[0, 1], [0, 2], [0, 3]]);
}

#[test]
fn a_requirement_between_the_placed_parts_is_measured_beside_one_without_a_place() {
    // Two blocks under the ground plate, 10 mm apart, and a plate on the slope beside them.
    let block = |x: f64| {
        format!(
            "let body = cut(move(box(10mm, 10mm, 6mm), {x}mm, 0mm, -6mm), \
             move(box(1mm, 1mm, 1mm), {x}mm, 0mm, -6mm));"
        )
    };
    let plates = [sloped(3.0), PLAIN.into(), block(-15.0), block(5.0)];
    for (what, code) in [
        ("clearance(p2, p3) >= 20mm", 1),
        ("clearance(p2, p3) >= 5mm", 3),
    ] {
        let ask = format!("obligation({what}, cnc_mill);\n");
        let source = machine(&plates, &[[0, 1], [0, 2], [0, 3]], &ask, "assembly(#)");
        let (run, _) = datum("beside", &source, &["verify", "m.datum"]);
        assert_eq!(run.code, Some(code), "{what}: {}", run.said);
    }
}

#[test]
fn a_plate_stands_on_one_that_is_an_stl() {
    let one = design(&[cut(NOTCH)], "");
    let (built, from) = datum("as_stl", &one, &["build", "m.datum", "-o", "plate.stl"]);
    assert_eq!(built.code, Some(0), "{}", built.said);
    let from = from.join("plate.stl");
    let mesh = "let body = its_plate;";
    for (name, plates) in [
        ("stl_under", [mesh.to_string(), cut(NOTCH)]),
        ("stl_over", [cut(NOTCH), mesh.to_string()]),
        ("stl_both", [mesh.to_string(), raised(mesh, 4.0)]),
    ] {
        let import = "import_geometry its_plate \"plate.stl\";\n";
        let source = format!("{import}{}", design(&plates, ""));
        let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("stack_{name}"));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::copy(&from, dir.join("plate.stl")).unwrap();
        // (Every triangle of an STL is a body in the STEP.)
        let all = extents(name, &source);
        let foot = all.iter().map(|e| e[0]).fold(f64::MAX, f64::min);
        let top = all.iter().map(|e| e[1]).fold(f64::MIN, f64::max);
        assert!(
            foot.abs() < 1e-3 && (top - 12.0).abs() < 1e-3,
            "{name}: {foot} to {top}"
        );
    }
}

#[test]
fn a_plate_stands_on_one_with_a_free_form_face() {
    // A thin curved skin is cut out of the lower plate: its offset faces have no exact description.
    let rows = "[[(-9mm, 8mm, 2mm), (-3mm, 8mm, 3mm), (3mm, 8mm, 2mm)], \
                [(-9mm, 12mm, 3mm), (-3mm, 12mm, 4.5mm), (3mm, 12mm, 3mm)], \
                [(-9mm, 16mm, 2mm), (-3mm, 16mm, 3mm), (3mm, 16mm, 2mm)]]";
    let hollow = cut(&format!("thicken(surface_patch({rows}), 1mm)"));
    assert_eq!(
        feet("free_form", &design(&[hollow, PLAIN.into()], ""), 2),
        [0.0, 6.0]
    );
}

#[test]
fn a_seat_under_many_levels_is_found() {
    // A staircase of 201 steps of 0.1 mm rises beside a narrow plate, from the top of the base.
    let mut outline = vec![(20.1, -0.5), (0.0, -0.5), (0.0, 20.1)];
    for step in (0..201).rev() {
        let (x, y) = (0.1 * f64::from(201 - step), 0.1 * f64::from(step));
        outline.extend([(x, y + 0.1), (x, y)]);
    }
    let outline: Vec<String> = outline
        .iter()
        .map(|(x, y)| format!("({x:.1}mm, {y:.1}mm)"))
        .collect();
    let base = format!(
        "{BORED} let stairs = rotate(extrude(polygon_profile([{}]), 5mm, datum_z()), 1, 0, 0, 90deg); \
         let body = fuse(bored, move(stairs, 12mm, 2.5mm, 6mm));",
        outline.join(", ")
    );
    let narrow = PLAIN.replace("40mm", "20mm");
    let source = design(&[base, narrow], "");
    assert_eq!(feet("stairs", &source, 2), [0.0, 6.0]);
}

#[test]
fn a_parametric_export_cannot_follow_a_measured_height() {
    let notched = cut(NOTCH);
    let source = design(&[notched.clone(), notched], "");
    let args = ["export", "m.datum", "--target", "fusion", "-o", "out"];
    let (run, dir) = datum("param", &source, &args);
    assert_ne!(run.code, Some(0), "{}", run.said);
    assert!(run.said.contains("E0369"), "{}", run.said);
    assert!(!dir.join("out").exists(), "{}", run.said);
}

#[test]
fn a_parametric_export_follows_plates_that_are_drawn_off_the_ground() {
    let source = design(&[raised(PLAIN, 1.0), raised(PLAIN, 4.0)], "");
    let args = ["export", "m.datum", "--target", "fusion", "-o", "out"];
    let (run, dir) = datum("param_off", &source, &args);
    assert_eq!(run.code, Some(0), "{}", run.said);
    assert!(dir.join("out").exists(), "{}", run.said);
}
