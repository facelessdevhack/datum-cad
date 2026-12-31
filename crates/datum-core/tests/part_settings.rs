//! What a part keeps of its process, material and print orientation when it is changed (LANGUAGE.md §7.4).

use datum_core::assembly::leaf_members;
use datum_core::ir::PartManufacturing;
use datum_core::{compile, CompileResult};

/// `fn main` of a design whose default process is `fdm`.
fn main_of(body: &str) -> String {
    format!("fn main() {{\n process fdm;\n {body}\n }}")
}

fn accepted(body: &str) -> CompileResult {
    let r = compile(&main_of(body));
    assert!(r.accepted(), "{body}\n{:#?}", r.diagnostics);
    r
}

fn errors(body: &str) -> Vec<String> {
    let r = compile(&main_of(body));
    let codes = r.diagnostics.iter().filter_map(|d| d.code.clone());
    codes.filter(|c| c.starts_with('E')).collect()
}

/// Process, material and print orientation, as text.
fn say(made: &PartManufacturing) -> (String, String, [f64; 3]) {
    let process = made.process.map_or("none", |p| p.ident());
    let material = made.material.map_or("none", |m| m.ident);
    (process.into(), material.into(), made.print_up)
}

/// What each part of the deliverables of `r` is made of, in their order.
fn made(r: &CompileResult) -> Vec<(String, String, [f64; 3])> {
    let design = r.design.as_ref().expect("a design");
    let roots = r.emits.iter().filter_map(|e| e.shape);
    let parts = roots.flat_map(|root| leaf_members(design, root));
    parts
        .map(|part| say(&design.part_manufacturing(part)))
        .collect()
}

fn is(process: &str, material: &str, up: [f64; 3]) -> (String, String, [f64; 3]) {
    (process.into(), material.into(), up)
}

/// A part with all three settings, none of them the default.
const A: &str = "let a = box(20mm, 20mm, 10mm);
    a.process = cnc_mill; a.material = aluminium_6061; a.print_up = (1, 0, 0);
    let tool = box(10mm, 10mm, 10mm);
    tool.process = sla; tool.material = abs; tool.print_up = (0, 1, 0);";

#[test]
fn an_operation_that_changes_one_part_keeps_its_settings() {
    for change in [
        "move(a, 1mm, 2mm, 3mm)",
        "cut(a, tool)",
        "cut_opt(a, tool)",
        "bore_hole(a, 3mm, datum_z())",
        "fillet(a, 1mm)",
        "chamfer(a, 1mm)",
        "fillet_edges(a.edge_vertical, 1mm)",
        "chamfer_edges(a.edge_vertical, 1mm)",
        "fillet_in(a, 1mm, tool)",
        "chamfer_in(a, 1mm, tool)",
        "shell(a, a.face_top, 1mm)",
        "insertion_channel(a, tool, a.face_top, 4mm, 0.3mm)",
        "move(cut(fillet(move(a, 1mm, 0mm, 0mm), 1mm), tool), 0mm, 1mm, 0mm)",
    ] {
        let r = accepted(&format!("{A}\n let b = {change}; emit b;"));
        let want = is("cnc_mill", "aluminium_6061", [1.0, 0.0, 0.0]);
        assert_eq!(made(&r), [want], "{change}");
        assert_eq!(r.emits[0].process.as_deref(), Some("cnc_mill"), "{change}");
    }
}

#[test]
fn a_rotation_turns_the_print_orientation_with_the_part() {
    // A quarter turn about +Z takes +X to +Y; one about +Y then leaves +Y.
    for (change, up) in [
        ("rotate(a, 0, 0, 1, 90deg)", [0.0, 1.0, 0.0]),
        (
            "rotate(rotate(a, 0, 0, 1, 90deg), 0, 1, 0, 90deg)",
            [0.0, 1.0, 0.0],
        ),
        ("rotate(a, 0, 1, 0, 90deg)", [0.0, 0.0, -1.0]),
        (
            "move(rotate(a, 0, 0, 1, 180deg), 5mm, 0mm, 0mm)",
            [-1.0, 0.0, 0.0],
        ),
    ] {
        let r = accepted(&format!("{A}\n emit {change};"));
        let want = is("cnc_mill", "aluminium_6061", up);
        assert_eq!(made(&r), [want], "{change}");
    }
    // One that is written on the turned part is in its frame as it stands.
    let r = accepted(&format!(
        "{A}\n let b = rotate(a, 0, 0, 1, 90deg); b.print_up = (0, 0, -1); emit b;"
    ));
    assert_eq!(made(&r)[0].2, [0.0, 0.0, -1.0]);
}

#[test]
fn an_operation_that_makes_a_new_part_has_none() {
    for new in [
        "fuse(a, tool)",
        "intersect(a, tool)",
        "mirror(a, 1, 0, 0)",
        "linear_pattern(a, 3, 30mm, datum_z())",
        "circular_pattern(a, 4, 40mm, datum_z())",
    ] {
        let r = accepted(&format!("{A}\n emit {new};"));
        assert_eq!(made(&r), [is("fdm", "none", [0.0, 0.0, 1.0])], "{new}");
        assert_eq!(r.emits[0].process.as_deref(), Some("fdm"), "{new}");
        let read = format!("{A}\n let b = {new}; let m = b.material; emit b;");
        assert_eq!(errors(&read), ["E0709"], "{new}");
    }
    // A `union` has no settings of its own; its members keep theirs.
    let union = "let b = union(a, move(tool, 30mm, 0mm, 0mm));";
    let read = format!("{A}\n {union} let m = b.material; emit b;");
    assert_eq!(errors(&read), ["E0709"]);
    let r = accepted(&format!("{A}\n {union} emit b;"));
    let materials: Vec<String> = made(&r).into_iter().map(|m| m.1).collect();
    assert_eq!(materials, ["aluminium_6061", "abs"]);
}

#[test]
fn the_tool_of_a_cut_gives_nothing() {
    let r = accepted(
        "let blank = box(20mm, 20mm, 10mm);
         let tool = box(10mm, 10mm, 10mm);
         tool.process = sla; tool.material = abs; tool.print_up = (0, 1, 0);
         emit cut(blank, tool);",
    );
    assert_eq!(made(&r), [is("fdm", "none", [0.0, 0.0, 1.0])]);
}

#[test]
fn the_material_of_a_changed_part_can_be_read() {
    accepted(&format!(
        "{A}\n let b = move(a, 1mm, 0mm, 0mm);
         require(b.material.density == aluminium_6061.density);
         emit b;"
    ));
}

#[test]
fn what_is_written_on_the_changed_part_wins_and_the_original_keeps_its_own() {
    let r = accepted(&format!(
        "{A}\n let b = move(a, 30mm, 0mm, 0mm);
         b.process = turning; b.material = mild_steel; b.print_up = (0, 0, -1);
         emit a; emit b;"
    ));
    assert_eq!(
        made(&r),
        [
            is("cnc_mill", "aluminium_6061", [1.0, 0.0, 0.0]),
            is("turning", "mild_steel", [0.0, 0.0, -1.0]),
        ]
    );
}

#[test]
fn a_setting_written_after_the_change_reaches_it_unless_it_has_its_own() {
    let r = accepted(
        "let a = box(10mm, 10mm, 10mm);
         let b = move(a, 20mm, 0mm, 0mm);
         let c = move(a, 40mm, 0mm, 0mm);
         c.material = petg;
         a.material = abs; a.print_up = (1, 0, 0);
         emit a; emit b; emit c;",
    );
    let materials: Vec<String> = made(&r).into_iter().map(|m| m.1).collect();
    assert_eq!(materials, ["abs", "abs", "petg"]);
    assert_eq!(made(&r)[2].2, [1.0, 0.0, 0.0]);
}

#[test]
fn the_fdm_settings_are_kept_and_layered_field_by_field() {
    let r = accepted(
        "let a = box(10mm, 10mm, 10mm);
         a.process = fdm { infill: 0.5, perimeters: 4 };
         let b = move(a, 20mm, 0mm, 0mm);
         b.process = fdm { perimeters: 6 };
         let c = move(a, 40mm, 0mm, 0mm);
         emit b; emit c;",
    );
    let design = r.design.as_ref().expect("a design");
    let settings: Vec<(f64, f64)> = r
        .emits
        .iter()
        .filter_map(|e| design.part_manufacturing(e.shape?).fdm)
        .map(|f| (f.infill.value, f.perimeters.value))
        .collect();
    assert_eq!(settings, [(0.5, 6.0), (0.5, 4.0)]);
}

#[test]
fn one_part_used_twice_and_a_list_of_copies() {
    let r = accepted(
        "let a = box(10mm, 10mm, 10mm);
         a.material = petg;
         let row = [move(a, i * 20mm, 0mm, 0mm) for i in 1..4];
         emit assembly(a, ..row);",
    );
    let materials: Vec<String> = made(&r).into_iter().map(|m| m.1).collect();
    assert_eq!(materials, ["petg", "petg", "petg", "petg"]);
}

#[test]
fn a_kept_setting_beats_that_of_the_assembly() {
    let r = accepted(&format!(
        "{A}\n let b = move(a, 30mm, 0mm, 0mm);
         let rig = assembly(b, box(1mm, 1mm, 1mm));
         rig.process = sla; rig.material = pla; rig.print_up = (0, 0, -1);
         emit rig;"
    ));
    assert_eq!(
        made(&r),
        [
            is("cnc_mill", "aluminium_6061", [1.0, 0.0, 0.0]),
            is("sla", "pla", [0.0, 0.0, -1.0]),
        ]
    );
}

#[test]
fn a_changed_part_is_one_part_like_any_other() {
    // Two names of the changed part that write different materials.
    let two = "let b = move(a, 1mm, 0mm, 0mm); let c = b; b.material = pla; c.material = petg;";
    assert_eq!(errors(&format!("{A}\n {two} emit b;")), ["E0707"]);
    // A name that wrote no process is made as the part it comes from.
    let other = "let b = move(a, 1mm, 0mm, 0mm); let c = b; c.process = sla; emit b;";
    let r = compile(&main_of(&format!("{A}\n {other}")));
    let message = &r.diagnostics.first().expect("a diagnostic").message;
    assert!(
        message.contains("`cnc_mill`, as that of the part it is made from"),
        "{message}"
    );
    assert_eq!(errors(&format!("{A}\n {other}")), ["E0707"]);
}

#[test]
fn a_kept_metal_on_a_part_made_fdm_is_e0708() {
    let changed = "let b = move(a, 1mm, 0mm, 0mm); b.process = fdm; emit b;";
    assert_eq!(errors(&format!("{A}\n {changed}")), ["E0708"]);
}

#[test]
fn a_load_case_and_a_mass_read_the_kept_material() {
    let beam = |material: &str| {
        format!(
            "let a = box(60mm, 10mm, 10mm);
             {material}
             let b = move(a, 0mm, 0mm, 5mm);
             let root = move(box(1mm, 20mm, 20mm), -1mm, -5mm, 0mm);
             let tip = move(box(1mm, 20mm, 20mm), 60mm, -5mm, 0mm);
             let bend = load_case(b, [fixture(root)], [force(tip, (0N, 0N, -50N))]);
             obligation(safety_factor(b, bend) >= 2.0, fdm);
             obligation(mass(b) <= 1N / standard_gravity(), fdm);
             emit b;"
        )
    };
    accepted(&beam("a.material = petg;"));
    assert_eq!(errors(&beam("")), ["E0804"]);
    let mass = "let a = box(1mm, 1mm, 1mm); let b = move(a, 1mm, 0mm, 0mm);
         obligation(mass(b) <= 1N / standard_gravity(), fdm); emit b;";
    assert_eq!(errors(mass), ["E0709"]);
}

#[test]
fn an_assembly_is_judged_by_its_members() {
    // The settings of an assembly are those of members that have none of their own.
    let machined = "let a = box(10mm, 10mm, 10mm); a.process = cnc_mill;
        let asm = assembly(a); asm.material = aluminium_6061; emit asm;";
    accepted(machined);
    assert_eq!(
        errors(&machined.replace("a.process = cnc_mill;", "")),
        ["E0708"]
    );
}

#[test]
fn a_fuse_of_a_list_with_one_solid_is_refused_by_check() {
    let of = |n: usize| {
        format!("emit fuse(..[move(box(6mm, 6mm, 6mm), i * 4mm, 0mm, 0mm) for i in 0..{n}]);")
    };
    accepted(&of(2));
    assert_eq!(errors(&of(1)), ["E0480"]);
    assert_eq!(errors(&of(0)), ["E0480"]);
}
