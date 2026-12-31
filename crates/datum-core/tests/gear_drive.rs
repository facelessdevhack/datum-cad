//! `gear_drive`: what is a pair of gears that mesh, and what is refused (kernel-free).

use datum_core::pipeline::compile;

/// A frame with pins, wheels of module 1 on them (bore 6.6 on pins of 6) and a `gear_drive` each.
/// `wheels`: name, teeth, turn (deg), x, y, z (mm).
struct Train<'a> {
    wheels: &'a [(&'a str, u32, f64, f64, f64, f64)],
    /// The range of the first pivot.
    range: &'a str,
    /// The rest of `main`, before the `emit`.
    then: &'a str,
    parts: &'a str,
}

const HEAD: &str = r#"
struct Seat { d: Length }
fn pin(x: Length, y: Length) -> Solid { return move(cylinder(6mm, 40mm, datum_z()), x, y, 0mm); }
fn cog(n: Count, spin: Angle, x: Length, y: Length, z: Length) -> Solid {
    let teeth = rotate(spur_gear(1mm, n, 20deg, 6mm), 0, 0, 1, spin);
    return move(cut(teeth, move(cylinder(6.6mm, 20mm, datum_z()), 0mm, 0mm, -5mm)), x, y, z);
}
"#;

impl Train<'_> {
    fn source(&self) -> String {
        let mut frame = String::from("move(box(200mm, 200mm, 5mm), -100mm, -100mm, -5mm)");
        let (mut made, mut joined, mut parts) = (String::new(), String::new(), String::new());
        for (k, (name, teeth, spin, x, y, z)) in self.wheels.iter().enumerate() {
            frame += &format!(", pin({x}mm, {y}mm)");
            made += &format!("    let {name} = cog({teeth}, {spin}deg, {x}mm, {y}mm, {z}mm);\n");
            let range = if k == 0 { self.range } else { "" };
            joined += &format!(
                "    pivot(provide(frame.p{k}, Seat {{ d: 6mm }}, pin({x}mm, {y}mm)), \
                 provide({name}.bore, Seat {{ d: 6.6mm }}, pin({x}mm, {y}mm)){range});\n"
            );
            parts += &format!(", {name}");
        }
        format!(
            "{HEAD}fn main() {{\n    process fdm;\n    let frame = fuse({frame});\n{made}{joined}{}\n    \
             emit assembly(frame{parts}{});\n}}\n",
            self.then, self.parts
        )
    }
}

fn codes(source: &str) -> Vec<(String, String)> {
    let result = compile(source);
    let errors = result
        .diagnostics
        .iter()
        .filter(|d| d.severity == datum_core::diag::Severity::Error);
    errors
        .map(|d| {
            (
                d.code.clone().unwrap_or_default().to_string(),
                d.message.clone(),
            )
        })
        .collect()
}

fn accepted(source: &str) {
    assert_eq!(codes(source), [], "{source}");
}

fn refused(source: &str, code: &str, says: &[&str]) -> String {
    let found = codes(source);
    let [(got, message)] = &found[..] else {
        panic!("expected {code} alone, got {found:?}\n{source}");
    };
    assert_eq!(got, code, "{message}");
    for word in says {
        assert!(message.contains(word), "{word:?} is not in: {message}");
    }
    message.clone()
}

/// 16 and 24 teeth, the axes `distance` apart, the second one turned by `spin` and lifted by `z`.
fn pair(distance: f64, spin: f64, z: f64) -> String {
    Train {
        wheels: &[
            ("a", 16, 0.0, 0.0, 0.0, 10.0),
            ("b", 24, spin, distance, 0.0, 10.0 + z),
        ],
        range: ", -180deg, 180deg",
        then: "    gear_drive(a, b);",
        parts: "",
    }
    .source()
}

#[test]
fn two_gears_that_mesh_are_accepted() {
    accepted(&pair(20.01, 7.5, 0.0));
    accepted(&pair(20.1, 7.5, 0.0));
    accepted(&pair(20.1, 7.5 + 15.0, 4.0));
}

#[test]
fn the_wrong_distance_is_refused_with_the_right_one() {
    refused(
        &pair(19.8, 7.5, 0.0),
        "E0526",
        &["19.8000mm apart", "0.2000mm less", "8.0000mm + 12.0000mm"],
    );
    refused(&pair(20.6, 7.5, 0.0), "E0526", &["0.6000mm more"]);
    refused(&pair(30.0, 7.5, 0.0), "E0526", &["10.0000mm more"]);
}

#[test]
fn few_teeth_far_apart_let_go_of_each_other() {
    // Worked out apart (`lag.py`, outlines by trying): 10 teeth have a ratio of 1.18 at 10.2 mm and of 0.94 at 10.49 mm, where
    // the edges of the tips push on with 0.003 mm of lag; 7 teeth one of 0.86 at 7.49 mm, with 0.048 mm.
    let of = |teeth: u32, turn: f64, distance: f64| {
        Train {
            wheels: &[
                ("a", teeth, 0.0, 0.0, 0.0, 10.0),
                ("b", teeth, turn, distance, 0.0, 10.0),
            ],
            range: "",
            then: "    gear_drive(a, b);",
            parts: "",
        }
        .source()
    };
    accepted(&of(10, 18.0, 10.2));
    accepted(&of(10, 18.0, 10.49));
    refused(
        &of(7, 0.0, 7.49),
        "E0526",
        &["contact ratio 0.86", "more than 0.0200mm (0.02 modules)"],
    );
}

/// Gears of 20 teeth at the corners of a triangle or a square, each beside the next.
#[test]
fn three_gears_in_a_ring_lock_each_other_and_four_do_not() {
    let side = 20.05;
    // Of 21 teeth 60 deg are 3 1/2 and 120 deg are 7: as drawn, each of the three pairs has a tooth in a gap.
    let (wide, up) = (21.05, 21.05 * 3f64.sqrt() / 2.0);
    let three = Train {
        wheels: &[
            ("a", 21, 0.0, 0.0, 0.0, 10.0),
            ("b", 21, 0.0, wide, 0.0, 10.0),
            ("c", 21, 0.0, 0.5 * wide, up, 10.0),
        ],
        range: ", -90deg, 90deg",
        then: "    gear_drive(a, b);\n    gear_drive(b, c);\n    gear_drive(c, a);",
        parts: "",
    };
    refused(
        &three.source(),
        "E0529",
        &[
            "these 3 pairs of gears lock each other",
            "none of them can turn against the part that carries it",
        ],
    );
    let four = Train {
        wheels: &[
            ("a", 20, 0.0, 0.0, 0.0, 10.0),
            ("b", 20, 9.0, side, 0.0, 10.0),
            ("c", 20, 0.0, side, side, 10.0),
            ("d", 20, 9.0, 0.0, side, 10.0),
        ],
        range: ", -90deg, 90deg",
        then: "    gear_drive(a, b);\n    gear_drive(b, c);\n    gear_drive(c, d);\n    gear_drive(d, a);",
        parts: "",
    };
    accepted(&four.source());
}

#[test]
fn faces_side_by_side_are_refused() {
    refused(
        &pair(20.1, 7.5, 7.0),
        "E0526",
        &["1.0000mm apart along the axis"],
    );
    refused(
        &pair(20.1, 7.5, 5.5),
        "E0526",
        &["overlap by 0.5000mm", "less than the 1.0000mm"],
    );
}

#[test]
fn a_tooth_on_a_tooth_is_refused_and_the_turn_it_names_repairs_it() {
    let says = refused(&pair(20.1, 0.0, 0.0), "E0527", &["a tooth on a tooth"]);
    let turn = |says: &str| -> f64 {
        let of = says.split("the second gear by ").nth(1).expect("a turn");
        of.split('°')
            .next()
            .expect("a number")
            .parse()
            .expect("a number")
    };
    accepted(&pair(20.1, turn(&says), 0.0));
    let says = refused(&pair(20.1, 10.0, 0.0), "E0527", &["off the middle"]);
    assert!((turn(&says) + 2.5).abs() < 1e-3, "{says}");
    accepted(&pair(20.1, 10.0 + turn(&says), 0.0));
}

#[test]
fn what_has_no_teeth_or_other_teeth_is_refused() {
    let with = |b: &str, drive: &str| {
        format!(
            "{HEAD}fn main() {{\n    process fdm;\n    let frame = fuse(move(box(80mm, 80mm, 5mm), -40mm, -40mm, -5mm), \
             pin(0mm, 0mm), pin(20.1mm, 0mm));\n    let a = cog(16, 0deg, 0mm, 0mm, 10mm);\n    let b = {b};\n    \
             pivot(provide(frame.p, Seat {{ d: 6mm }}, pin(0mm, 0mm)), provide(a.bore, Seat {{ d: 6.6mm }}, pin(0mm, 0mm)));\n    \
             pivot(provide(frame.q, Seat {{ d: 6mm }}, pin(20.1mm, 0mm)), provide(b.bore, Seat {{ d: 6.6mm }}, pin(20.1mm, 0mm)));\n    \
             {drive}\n    emit assembly(frame, a, b);\n}}\n"
        )
    };
    let at = |gear: &str| format!("move({gear}, 20.1mm, 0mm, 10mm)");
    let drive = "gear_drive(a, b);";
    accepted(&with(
        &at("rotate(spur_gear(1mm, 24, 20deg, 6mm), 0, 0, 1, 7.5deg)"),
        drive,
    ));
    refused(
        &with(&at("cylinder(24mm, 6mm, datum_z())"), drive),
        "E0526",
        &["holds no gear"],
    );
    refused(
        &with(&at("spur_gear(1.25mm, 24, 20deg, 6mm)"), drive),
        "E0526",
        &["module 1mm", "module 1.25mm"],
    );
    refused(
        &with(&at("spur_gear(1mm, 24, 25deg, 6mm)"), drive),
        "E0526",
        &["20.000°", "25.000°"],
    );
    refused(
        &with(&at("helical_gear(1mm, 24, 20deg, 6mm, 15deg)"), drive),
        "E0526",
        &["15.0000°", "Give the second one 0.0000°"],
    );
    // Cut out of a disc the gear is a hole, not teeth; mirrored it has no frame.
    let hole = "cut(cylinder(40mm, 6mm, datum_z()), rotate(spur_gear(1mm, 24, 20deg, 6mm), 0, 0, 1, 7.5deg))";
    refused(
        &with(&at(hole), drive),
        "E0526",
        &["CUT with a gear", "`ring_gear("],
    );
    let turned = |by: &str| format!("rotate(spur_gear(1mm, 24, 20deg, 6mm), 0, 0, 1, {by}deg)");
    refused(
        &with(&at(&format!("mirror({}, 1, 0, 0)", turned("7.5"))), drive),
        "E0526",
        &["mirror image"],
    );
    // Two turned copies cut to one another have thinner teeth than any gear that was drawn.
    let source = with(&at("thin()"), drive).replace(
        "fn main()",
        "fn thin() -> Solid { let g = spur_gear(1mm, 24, 20deg, 6mm); \
         return intersect(rotate(g, 0, 0, 1, 7.4deg), rotate(g, 0, 0, 1, 7.6deg)); }\nfn main()",
    );
    refused(&source, "E0526", &["turned copies", "`backlash`"]);
    // Two gears on one hub: which one meshes has to be said.
    let both = format!(
        "fuse({}, move(spur_gear(1mm, 12, 20deg, 4mm), 0mm, 0mm, 5mm))",
        turned("7.5")
    );
    refused(&with(&at(&both), drive), "E0526", &["holds 2 gears"]);
    refused(
        &with(&at("spur_gear(1mm, 24, 20deg, 6mm)"), "gear_drive(a);"),
        "E0100",
        &[],
    );
}

// Value: protects=two racks at different speeds in a bend, a carrier that turns and two planets on it turn as a
// calculation on paper has them, at eleven stations; fails_when=a carrier's own turn is left out, a sign is wrong or
// the bend is taken as a straight; why_new=no design had all of it at once; seam=solve_pose; no_claim=the kernel
#[test]
fn a_differential_on_two_racks_in_a_bend_turns_as_worked_out_by_hand() {
    let result = compile(include_str!("fixtures/gear_differential.datum"));
    assert!(result.accepted(), "{:#?}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = datum_core::assembly::build_graph(&design);
    for k in 0..=10 {
        let s = 20.0 + 10.0 * f64::from(k);
        // The path: 50 mm straight on, then to the left about a centre 90 mm away. The racks run 5.5 and 10.5 mm to
        // the left, so nearer to that centre; the pinions (pitch radii 5 and 10) roll on them. Backwards past a pinion
        // on its left goes the rack, so it turns to the left: positive about the axis that points up.
        let way = |x: f64| s.min(50.0) - 20.0 + (s - 50.0).max(0.0) * (90.0 - x) / 90.0;
        let (low, high) = (way(5.5) / 5.0, way(10.5) / 10.0);
        // Equal suns that turn each other through two planets: the carrier goes the mean way. On it each sun of 18
        // turns by half the difference, and a planet of 12 by 18/12 of that, the one against the other.
        let carrier = (low + high) / 2.0;
        let planet = 18.0 / 12.0 * (low - high) / 2.0;
        let want = [s - 20.0, low, high, carrier, -planet, planet];
        let pose = datum_core::mechanism::solve_pose(&design, &graph, &[(0, 0, s - 20.0)]);
        assert!(pose.reached());
        for (j, want) in want.into_iter().enumerate() {
            let got = pose.coords[j][0];
            assert!(
                (got - want).abs() < 1e-7,
                "s = {s}, joint {j}: {got}, by hand {want}"
            );
        }
    }
}

// Value: protects=no force is settled in a machine whose gears do not carry it, and another machine of the file is left
// alone; fails_when=a load beside a gear_drive is settled as if the other shafts stood free, or a load elsewhere in the
// file refuses the gears; why_new=new; seam=pipeline
#[test]
fn forces_in_an_assembly_with_gears_are_refused_and_those_of_another_one_are_not() {
    let gears = pair(20.1, 7.5, 0.0);
    let end = gears.rfind('}').expect("the end of main");
    let with = |more: &str| format!("{}{more}\n}}\n", &gears[..end]);
    let says = ["not worked out yet", "`gear_drive`"];
    let on = |part: &str| format!("provide({part}.pressed, Seat {{ d: 6.6mm }}, pin(0mm, 0mm))");
    let load = |site: &str| format!("load({site}, (0N, 0N, -5N));");
    let first = gears
        .split("gear_drive(")
        .nth(1)
        .and_then(|s| s.split(',').next())
        .expect("a gear");
    refused(
        &with(&load(&on(first))),
        "E0841",
        &["a `load` in an assembly", says[0], says[1]],
    );
    // A carriage of its own on a rail of its own, pressed on.
    let other = "
    let way = move(cylinder(2mm, 20mm, datum_z()), 0mm, 0mm, 300mm);
    let bed = move(box(40mm, 40mm, 5mm), -20mm, -20mm, 290mm);
    let sled = move(box(10mm, 10mm, 10mm), -5mm, -5mm, 300mm);
    rail(provide(bed.way, Seat { d: 2.4mm }, way), provide(sled.way, Seat { d: 2mm }, way), 0mm, 10mm, 0mm);
    load(provide(sled.top, Seat { d: 1mm }, way), (0N, 0N, -5N));
    emit assembly(bed, sled);";
    accepted(&with(other));
    // A torque that is asked for at the drive of the train.
    let ends = gears
        .split("pivot(")
        .nth(1)
        .and_then(|s| s.split(");").next())
        .expect("the first pivot");
    let ends = ends.rsplit_once("))").map_or(ends, |(e, _)| e).to_string() + "))";
    let (axle, hub) = ends.split_once("), provide(").expect("two sides");
    let named = gears.replacen(
        &format!("pivot({ends}"),
        &format!("let axle = {axle}); let hub = provide({hub}; pivot(axle, hub"),
        1,
    );
    let end = named.rfind('}').expect("the end of main");
    let asked = format!(
        "{}    obligation(drive_torque(axle, hub) <= 5N * 1mm, fdm);\n}}\n",
        &named[..end]
    );
    refused(
        &asked,
        "E0841",
        &["the effort of a drive in an assembly", says[0]],
    );
}

// Value: protects=a spring that cannot move anything (every joint has its `at`) is refused beside gears like all other
// forces; fails_when=only machines whose forces settle are asked, and the spring's own checks run on a gearbox; why_new=no
// machine of this kind was tried; seam=pipeline
#[test]
fn a_spring_beside_gears_is_refused_where_every_joint_has_its_pose() {
    // The example's plunger on its rail, on the plate of the gears.
    let plunger = "
    let base = put(fuse(move(box(36mm, 24mm, 4mm), -12mm, -12mm, 0mm), move(cylinder(13mm, 42mm, datum_z()), 0mm, 0mm, 4mm),
        move(box(4mm, 4mm, 43mm), 16mm, -2mm, 3mm)));
    let bore = cylinder(13.6mm, 4mm, datum_z());
    let plunger = put(cut(fuse(cylinder(24mm, 4mm, datum_z()), move(box(11mm, 8mm, 4mm), 11mm, -4mm, 0mm)),
        fuse(bore, move(box(4.4mm, 4.4mm, 6mm), 15.8mm, -2.2mm, -1mm))));
    let guide = put(move(cylinder(13mm, 42mm, datum_z()), 0mm, 0mm, 4mm));
    let foot = put(cylinder(10mm, 1mm, datum_z()));
    glue(provide(frame.foot, Seat { d: 10mm }, foot), provide(base.foot, Seat { d: 10mm }, foot));
    rail(provide(base.guide, Seat { d: 13mm }, guide), provide(plunger.guide, Seat { d: 13.6mm }, put(bore)), 28mm, 32mm, 32mm);
    spring(provide(base.seat, Seat { d: 18mm }, guide), provide(plunger.seat, Seat { d: 18mm }, put(bore)),
        compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(provide(base.rod, Seat { d: 13mm }, guide), 0.7mm));";
    let source = |drive: &str| {
        let train = Train {
            wheels: &[
                ("a", 16, 0.0, 0.0, 0.0, 10.0),
                ("b", 24, 7.5, 20.1, 0.0, 10.0),
            ],
            range: ", -90deg, 90deg, 0deg",
            then: &format!("{drive}{plunger}"),
            parts: ", base, plunger",
        };
        let second = "pin(20.1mm, 0mm)));";
        let source = train.source();
        assert_eq!(source.matches(second).count(), 1);
        source.replace(second, "pin(20.1mm, 0mm)), -90deg, 90deg, 0deg);")
            + "fn put(q: Solid) -> Solid { return move(q, 60mm, 60mm, 0mm); }\n"
    };
    accepted(&source(""));
    refused(
        &source("    gear_drive(a, b);"),
        "E0841",
        &[
            "a spring in an assembly with a `gear_drive`",
            "not worked out yet",
        ],
    );
}

#[test]
fn a_gear_slides_along_its_shaft_while_it_turns() {
    for beta in [0.0_f64, 15.0] {
        let src = sliding_pair(
            [16, 24],
            20.1,
            beta,
            7.5,
            "-5mm, 5mm, 3mm",
            Some(", -180deg, 180deg"),
        );
        accepted(&src);
        let d = compile(&src).design.expect("gear pair");
        let g = datum_core::assembly::build_graph(&d);
        let pose = datum_core::assembly::solve(&d, &g);
        // z=3 mm on the 12 mm pitch radius, with the mate at rest.
        let angle = pose.coords[2][0];
        assert!(
            (angle - 3.0 * beta.to_radians().tan() / 12.0).abs() < 1e-9,
            "{angle}"
        );
        // Faces 6 mm wide, overlap at the worst end = 6 - 5.2 = 0.8 mm < 1 module.
        refused(
            &src.replace("-5mm, 5mm, 3mm", "-5mm, 5.2mm, 3mm"),
            "E0526",
            &["0.800", "1.000"],
        );
    }
}

fn sliding_pair(
    [first, second]: [u32; 2],
    distance: f64,
    hand: f64,
    phase: f64,
    range: &str,
    pivot: Option<&str>,
) -> String {
    let source = Train {
        wheels: &[
            ("a", first, 0.0, 0.0, 0.0, 10.0),
            ("b", second, phase, distance, 0.0, 10.0),
        ],
        range: pivot.unwrap_or_default(),
        then: "gear_drive(a, b);",
        parts: ", sled",
    }
    .source()
    .replace(
        "    let b =",
        &format!(
            "
    let sled = box(10mm, 8mm, 2mm);
    rail(provide(frame.guide, Seat {{ d: 6mm }}, pin({distance}mm, 0mm)),
         provide(sled.guide, Seat {{ d: 6.6mm }}, pin({distance}mm, 0mm)), {range});
    let b ="
        ),
    )
    .replace("provide(frame.p1", "provide(sled.p1");
    let source = if hand == 0.0 {
        source
    } else {
        source
            .replace(
                "spur_gear(1mm, n, 20deg, 6mm)",
                "helical_gear(1mm, n, 20deg, 6mm, hand)",
            )
            .replace("fn cog(n:", "fn cog(hand: Angle, n:")
            .replace("let a = cog(", &format!("let a = cog(-{hand}deg, "))
            .replace("let b = cog(", &format!("let b = cog({hand}deg, "))
    };
    if pivot.is_none() {
        source
            .replace("pivot(provide(frame.p0", "glue(provide(frame.p0")
            .replace("a.bore, Seat { d: 6.6mm }", "a.bore, Seat { d: 6mm }")
    } else {
        source
    }
}

#[test]
fn an_axial_helix_can_turn_against_a_fixed_gear() {
    let source = sliding_pair([16, 24], 20.1, 15.0, 7.5, "-4mm, 4mm, 3mm", None);
    for pair in ["gear_drive(a, b)", "gear_drive(b, a)"] {
        let src = source.replace("gear_drive(a, b)", pair);
        accepted(&src);
        let d = compile(&src).design.expect("gear pair");
        let g = datum_core::assembly::build_graph(&d);
        let pose = datum_core::assembly::solve(&d, &g);
        // z=3 mm on r=12 with the first gear fixed.
        assert!((pose.coords[1][0] - 3.0 * 15f64.to_radians().tan() / 12.0).abs() < 1e-9);
    }
}

#[test]
fn the_teeth_must_still_push_at_both_ends_of_the_stroke() {
    // At 7.49 mm a pair of 7-tooth gears has a transverse ratio of about 0.86.
    // 6 tan(5°)/π adds 0.167, but 1 tan(5°)/π adds only 0.028.
    let src = |range| sliding_pair([7, 7], 7.49, 5.0, 0.0, range, Some(""));
    accepted(&src("-1mm, 1mm, 0mm"));
    for range in ["-5mm, 0mm, 0mm", "0mm, 5mm, 0mm"] {
        refused(
            &src(range),
            "E0526",
            &["contact ratio", "0.0200mm", "axial"],
        );
    }
}

fn coupled_pair() -> String {
    pair(20.1, 7.5, 0.)
        .replace(
            "pivot(provide(frame.p0",
            "let first = pivot(provide(frame.p0",
        )
        .replace(
            "pivot(provide(frame.p1",
            "let second = pivot(provide(frame.p1",
        )
}

#[test]
fn couple_cannot_repeat_or_lock_the_gear_pair() {
    // The gears turn in opposite directions, 16 teeth to 24.
    for (ratio, code, why) in [
        ("-16/24", "E0648", "not needed"),
        ("-16/24+0.0000000005", "E0648", "not needed"),
        ("1", "E0529", "cannot turn"),
    ] {
        let s = coupled_pair().replace(
            "emit assembly",
            &format!("couple(first,second,{ratio}); emit assembly"),
        );
        let r = compile(&s);
        assert!(
            r.diagnostics.iter().any(|d| d.code.as_deref() == Some(code)
                && d.message.contains(why)
                && !d.labels.is_empty()),
            "{:?}",
            r.diagnostics
        );
    }
}

#[test]
fn split_the_stroke_through_gears() {
    let s=coupled_pair().replace("emit assembly",r#"
        let slide_body=box(3mm,3mm,3mm);
        let travel=rail(provide(frame.guide,Seat { d: 6mm },pin(40mm,0mm)),
                        provide(slide_body.eye,Seat { d: 6.6mm },pin(40mm,0mm)),0mm,3mm);
        couple(second,travel,[(-121deg,0mm),(-10.5deg,0mm),(-10deg,5mm),(-9.5deg,0mm),(121deg,0mm)]);
        emit assembly"#).replace("frame, a, b)","frame, a, b, slide_body)");
    let short = compile(&s.replace("121deg", "119deg"));
    assert!(
        short
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0646") && d.message.contains("119")),
        "{:?}",
        short.diagnostics
    );
    let r = compile(&s);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    let g = datum_core::assembly::build_graph(&d);
    let report =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    // -10° at the 24-tooth wheel is +15° at its 16-tooth drive.
    assert!(
        report
            .sweeps
            .iter()
            .any(|s| s.out_of_range.iter().any(|&(j, x, y)| j == 2
                && (x.to_degrees() - 15.).abs() < 1e-6
                && (y - 5.).abs() < 1e-6)),
        "{report:?}"
    );
}
