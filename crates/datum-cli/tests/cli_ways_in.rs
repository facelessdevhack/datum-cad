//! The ways a part goes in: along the walls of its pocket however that is turned, and never through a
//! wall that is thinner than the distance between two samples of the way.

use std::process::Command;

/// `datum assembly` of `source`: the exit code, and all it says.
fn assembly(name: &str, source: &str) -> (Option<i32>, String) {
    let file =
        std::env::temp_dir().join(format!("datum_ways_in_{name}_{}.datum", std::process::id()));
    std::fs::write(&file, source).expect("write the design");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["assembly", file.to_str().expect("a path in UTF-8")])
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let _ = std::fs::remove_file(&file);
    let said = [out.stdout, out.stderr].map(|s| String::from_utf8_lossy(&s).into_owned());
    (out.status.code(), said.concat())
}

fn ordered(name: &str, source: &str) {
    let (code, said) = assembly(name, source);
    assert_eq!(code, Some(0), "{source}\n{said}");
    assert!(said.contains("ORDERED: "), "{said}");
}

/// The program finds no way for it, and says so or proves that there is none. (Between the sheets and pockets here there is
/// often more room than a proof takes.)
fn shut_in(name: &str, source: &str) {
    let (code, said) = assembly(name, source);
    let (found, proven) = ("INDETERMINATE: no way found for ", "NO-ORDER: ");
    let not_found = code == Some(3) && said.contains(found) && !said.contains(proven);
    let proven = code == Some(1) && said.contains(proven);
    assert!(not_found || proven, "{code:?}\n{source}\n{said}");
}

// Value: protects=a sheet shut in below a wall thinner than the sample distance is not ordered through
// it, wherever the samples lie (the post sets that); fails_when=a sweep is judged at its samples alone.
#[test]
fn a_thin_sheet_does_not_pass_a_thin_wall() {
    for post in [21, 46] {
        shut_in(
            &format!("sheet_{post}"),
            &format!(
                "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let room = fuse(move(box(20mm, 20mm, 5mm), 10mm, 10mm, 5mm), move(box(20mm, 20mm, 30mm), 10mm, 10mm, 10.8mm));
    let base = fuse(cut(box(40mm, 40mm, 20mm), room), move(box(5mm, 5mm, {post}mm), 35mm, 35mm, 0mm));
    let sheet = move(box(12mm, 12mm, 1mm), 14mm, 14mm, 5mm);
    let at = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 5mm);
    glue(provide(base.s, Seat {{ d: 1mm }}, at), provide(sheet.s, Seat {{ d: 1mm }}, at));
    emit assembly(base, sheet);
}}"
            ),
        );
    }
}

// Value: protects=a coaxial seat is excused where it is, not on the way out of it: a flange shut in below
// a lip closer than the first sample has no way out, also when it is pressed in below that; a press fit
// has one; fails_when=the first stretch of the way is excused with the seat, or an overlap that only
// shrinks blocks.
#[test]
fn a_seat_with_a_lip_over_it_is_shut() {
    // The hole the flange sits in is `tight` wide (it is 10 mm) up to `free`, then 12 mm wide; the lip
    // leaves a hole of 2 mm.
    let housing = |tight: &str, free: &str, lip: bool| {
        let cut = "cut(box(20mm, 20mm, 10mm), fuse(seat, room, hole))";
        let body = match lip {
            true => {
                format!("fuse({cut}, cut(move(box(14mm, 14mm, 0.08mm), 3mm, 3mm, 1.12mm), hole))")
            }
            false => cut.to_string(),
        };
        format!(
            "struct Bore {{ d: Length, fit: FitClass }}
struct Shaft {{ d: Length, fit: FitClass }}
fn main() {{
    process fdm;
    let seat = move(box({tight}, {tight}, 0.12mm), 10mm - {tight} / 2, 10mm - {tight} / 2, 1mm);
    let room = move(box(12mm, 12mm, 20mm), 4mm, 4mm, {free});
    let hole = move(box(2mm, 2mm, 5mm), 9mm, 9mm, 1mm);
    let housing = {body};
    let flange = move(box(10mm, 10mm, 0.08mm), 5mm, 5mm, 1mm);
    let at = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 1mm);
    connect(provide(housing.b, Bore {{ d: 10mm, fit: H7 }}, at), provide(flange.s, Shaft {{ d: 10mm, fit: p6 }}, at));
    emit assembly(housing, flange);
}}"
        )
    };
    // (A shaft that turns in its bore is loose: the exit code is that.)
    let says = |name: &str, source: &str, what: &str| {
        let said = assembly(name, source).1;
        assert!(said.contains(what), "{source}\n{said}");
    };
    // (The lip is thinner than what a way may share: too thin for a proof.)
    let lip = "INDETERMINATE: no way found for `flange` (part #1)";
    says("lip", &housing("12mm", "1.12mm", true), lip);
    says("lip_over_a_press_fit", &housing("8mm", "1.05mm", true), lip);
    says("press_fit", &housing("8mm", "1.05mm", false), "ORDERED: ");
}

// Value: protects=a part whose marker does not point along its pocket goes in along the walls of that,
// at any angle; fails_when=only the mates and the axes of the world are tried.
#[test]
fn a_pocket_is_open_along_its_own_walls() {
    for angle in [15, 30, 60] {
        ordered(
            &format!("pocket_{angle}"),
            &format!(
                "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let body = rotate(cut(move(box(12mm, 8mm, 8mm), 7mm, -4mm, -0.5mm), move(box(12mm, 5mm, 5mm), 8.5mm, -2.5mm, 1mm)), 0, 0, 1, {angle}deg);
    let pill = rotate(move(box(7mm, 4mm, 4mm), 9mm, -2mm, 1mm), 0, 0, 1, {angle}deg);
    let q = rotate(move(m, 13mm, 0mm, 1mm), 0, 0, 1, {angle}deg);
    glue(provide(body.q, Seat {{ d: 1mm }}, q), provide(pill.q, Seat {{ d: 1mm }}, q));
    emit assembly(body, pill);
}}"
            ),
        );
    }
}

// Value: protects=which of the faces round it a part is tried along does not hang on the order of the
// parts: the slider's way out, along its bore, is as good as the twelfth and the thirteenth direction,
// for the bore of a second housing beside it has the same size; fails_when=the first of two equal ones is
// kept (NO-ORDER with that housing first, ORDERED with it second).
#[test]
fn the_way_out_does_not_hang_on_the_order_of_the_parts() {
    // Eleven larger rods round it: the axis and the angle they are turned by, and where they are (mm).
    let rods = [
        [0.48640, -0.42829, 139.6023, 7.512, -6.338, -10.793],
        [-0.46493, 0.79275, 66.7851, 6.548, 9.635, -8.181],
        [0.70136, 0.00850, 44.5402, -4.773, -6.485, -9.755],
        [-0.17334, -0.40321, 26.0330, 9.727, -4.443, 8.443],
        [-0.73111, -0.33662, 53.5991, 7.291, 10.533, 1.954],
        [-0.85048, 0.36800, 67.9239, -4.157, 12.563, 0.32],
        [0.04275, -0.93529, 110.5660, -12.201, 3.921, 4.507],
        [0.43365, -0.71467, 56.7146, 12.014, -8.960, -5.831],
        [0.78471, -0.00764, 128.3025, 2.940, -0.518, 11.058],
        [0.37731, 0.69872, 52.5687, -11.595, 9.007, 10.777],
        [0.86244, -0.11488, 60.4659, 1.567, -6.702, -9.321],
    ];
    let rods = rods.map(|[ax, ay, turn, x, y, z]| {
        format!("move(rotate(rod(), {ax}, {ay}, 0, {turn}deg), {x}mm, {y}mm, {z}mm)")
    });
    for (case, order) in ["bored, across", "across, bored"].iter().enumerate() {
        ordered(
            &format!("equal_bores_{case}"),
            &format!(
                "struct Seat {{ d: Length }}
fn housing() -> Solid {{
    return cut(sphere(12mm), move(cylinder(6.4mm, 20mm, datum_z()), 0mm, 0mm, -4mm));
}}
fn rod() -> Solid {{
    return fuse(move(cylinder(5mm, 18mm, datum_z()), 0mm, 0mm, -9mm), move(sphere(5mm), 0mm, 0mm, -9mm), move(sphere(5mm), 0mm, 0mm, 9mm));
}}
fn main() {{
    process fdm;
    let bored = fuse(move(rotate(housing(), -1, 1, 0, 54.7356deg), 0.577mm, 0.577mm, 0.577mm), {});
    let across = move(rotate(housing(), 1, -0.6, 0, 21deg), -5.838mm, -6.874mm, 8.154mm);
    let slider = move(box(3.6mm, 3.6mm, 3.6mm), -1.655mm, -1.655mm, -1.655mm);
    let m = cylinder(1mm, 1mm, datum_z());
    let n = move(m, -5.838mm, -6.874mm, 8.154mm);
    glue(provide(bored.b, Seat {{ d: 1mm }}, m), provide(slider.b, Seat {{ d: 1mm }}, m));
    glue(provide(bored.c, Seat {{ d: 1mm }}, n), provide(across.c, Seat {{ d: 1mm }}, n));
    emit assembly({order}, slider);
}}",
                rods.join(", ")
            ),
        );
    }
}

// Value: protects=a path with turns is found for parts that stand askew as for those along the axes of
// the world; fails_when=the search turns and steps along the axes of the world alone.
#[test]
fn a_capsule_is_turned_out_of_a_frame_that_stands_askew() {
    ordered(
        "capsule",
        "struct Seat { d: Length }
fn main() {
    process fdm;
    let floor = move(box(12mm, 12mm, 3mm), -6mm, -6mm, -2mm);
    let roof = move(box(12mm, 12mm, 2.5mm), -6mm, -6mm, 4.5mm);
    let left = move(box(1mm, 12mm, 8mm), -6mm, -6mm, -1.5mm);
    let right = move(box(1mm, 12mm, 8mm), 5mm, -6mm, -1.5mm);
    let back = move(box(12mm, 1mm, 8mm), -6mm, -6mm, -1.5mm);
    let face_a = move(box(4.75mm, 1mm, 8mm), -6mm, 5mm, -1.5mm);
    let face_b = move(box(4.75mm, 1mm, 8mm), 1.25mm, 5mm, -1.5mm);
    let frame = rotate(fuse(floor, roof, left, right, back, face_a, face_b), 0, 0, 1, 30deg);
    let capsule = rotate(move(box(5mm, 2mm, 3.1mm), -2.5mm, -1mm, 1.2mm), 0, 0, 1, 30deg);
    let marker = cylinder(1mm, 1mm, datum_z());
    glue(provide(frame.seat, Seat { d: 1mm }, marker), provide(capsule.seat, Seat { d: 1mm }, marker));
    emit assembly(frame, capsule);
}",
    );
}

// Value: protects=random pockets at random angles against the answer worked out by hand: free along the
// pocket, or shut by a wall from 0.3 mm on somewhere across it; fails_when=a wall is missed between two
// samples, or the way along a turned pocket is not found.
#[test]
fn a_random_pocket_is_open_exactly_when_nothing_stands_across_it() {
    let mut state = 20_261_227_u64;
    let mut next = |from: f64, to: f64| {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        let part = (state >> 40) as f64 / (1_u64 << 24) as f64;
        ((from + part * (to - from)) * 100.0).round() / 100.0
    };
    for case in 0..12 {
        // Open along +x: the pocket (`wide` x `high`), the part in it with a gap all round, and the wall.
        let (wide, high, long) = (next(4.0, 12.0), next(4.0, 12.0), next(20.0, 50.0));
        let (gap, thick, wall) = (next(0.1, 0.5), next(0.5, 4.0), next(0.3, 1.2));
        let at = next(thick + 0.5, long - 2.0);
        // (Few of them: that nothing gets out is a long search.)
        let shut = case % 3 == 0;
        // (An open one has a sill the part passes over.)
        let up = if shut { high } else { gap / 2.0 };
        let turn = ["0, 0, 1", "0, 1, 0", "1, 2, 3"][case / 3 % 3];
        let turn = format!("{turn}, {}deg", next(0.0, 360.0));
        let source = format!(
            "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let pocket = move(box({long}mm, {wide}mm, {high}mm), 0mm, {y}mm, 0mm);
    let block = move(box({x}mm, {wide}mm + 6mm, {high}mm + 6mm), -3mm, {y}mm - 3mm, -3mm);
    let wall = move(box({wall}mm, {wide}mm + 1mm, {up}mm + 1mm), {at}mm, {y}mm - 0.5mm, -1mm);
    let body = rotate(fuse(cut(block, pocket), wall), {turn});
    let part = rotate(move(box({thick}mm, {wide}mm - {gap}mm * 2, {high}mm - {gap}mm * 2), 0.1mm, {y}mm + {gap}mm, {gap}mm), {turn});
    let q = rotate(cylinder(1mm, 1mm, datum_z()), {turn});
    glue(provide(body.q, Seat {{ d: 1mm }}, q), provide(part.q, Seat {{ d: 1mm }}, q));
    emit assembly(body, part);
}}",
            y = -wide / 2.0,
            x = long + 2.0,
        );
        match shut {
            true => shut_in(&format!("random_{case}"), &source),
            false => ordered(&format!("random_{case}"), &source),
        }
    }
}
