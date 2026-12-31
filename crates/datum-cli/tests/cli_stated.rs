use std::process::Command;

fn run(case: &str, source: &str, flags: &[&str]) -> (Option<i32>, String) {
    let here = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("stated-{case}-{}", std::process::id()));
    std::fs::create_dir_all(&here).expect("dir");
    let src = here.join("machine.datum");
    std::fs::write(&src, source).expect("source");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("assembly")
        .arg(&src)
        .args(flags)
        .env("DATUM_GATE_CACHE", here.join("cache"))
        .env("RAYON_NUM_THREADS", "2")
        .env(
            "DATUM_ASSEMBLY_PROFILE",
            if case == "swapped" || case == "copies" || case == "bolted-copies" {
                "1"
            } else {
                "0"
            },
        )
        .output()
        .expect("datum");
    (
        out.status.code(),
        format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        ),
    )
}

const BOLTS: &str = include_str!("fixtures/stated/bolts.datum");

#[test]
fn skipped_and_covered_are_open() {
    for flags in [&["--no-order"][..], &["--no-order", "--brief"]] {
        let (code, text) = run("skip", BOLTS, flags);
        assert_eq!(code, Some(0), "{text}");
        assert!(
            text.contains("NOT CHECKED: mounting order")
                && text.contains("NOT CHECKED: tool access"),
            "{text}"
        );
        assert!(
            !text.contains("OBSTRUCTED") && !text.contains("collision-free insertion order"),
            "{text}"
        );
    }
    for _ in 0..2 {
        let (code, text) = run("skip", BOLTS, &["--json", "--no-order"]);
        assert_eq!(code, Some(0), "{text}");
        let records: Vec<serde_json::Value> = text
            .lines()
            .filter_map(|s| serde_json::from_str(s).ok())
            .collect();
        let skipped = records
            .iter()
            .filter(|v| v["kind"] == "check" && v["status"] == "not_checked")
            .count();
        assert!(skipped >= 2, "{text}");
        assert_eq!(
            records.last().expect("result")["not_checked"],
            skipped,
            "{text}"
        );
    }
    let (code, text) = run("skip", BOLTS, &["--find-order"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(text.contains("steps: [plate, lid]"), "{text}");
}

#[test]
fn short_or_tight_bolts_still_fail() {
    for bad in [
        BOLTS.replace("M3, 12", "M3, 6"),
        BOLTS.replace("3.6mm", "2mm"),
    ] {
        let (code, text) = run("short", &bad, &["--no-order"]);
        assert_eq!(code, Some(1), "{text}");
    }
}

fn regression(case: &str, source: &str, good: &str, bad: &str) {
    let (code, text) = run(case, source, &[]);
    assert_eq!(code, Some(0), "{text}");
    let (code, text) = run(case, &source.replace(good, bad), &[]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("step 1") && text.contains("leg ") && !text.contains("NO-ORDER"),
        "{text}"
    );
}

#[test]
fn lifted_pair() {
    regression(
        "lift",
        include_str!("fixtures/stated/issue196.datum"),
        "-3.2mm",
        "-1mm",
    );
}
#[test]
fn slotted_pair() {
    regression(
        "slot",
        include_str!("fixtures/stated/issue379.datum"),
        "-40mm, 0mm, 0mm",
        "40mm, 0mm, 0mm",
    );
}
#[test]
fn three_corners() {
    regression(
        "channel",
        include_str!("fixtures/stated/issue569.datum"),
        "-28mm",
        "-10mm",
    );
}
#[test]
fn under_roof() {
    // #570: the groove opens before the next stop. Retention stays undecided.
    let src = include_str!("fixtures/stated/issue570.datum");
    let (code, text) = run("roof", src, &[]);
    assert_eq!(code, Some(3), "{text}");
    assert!(
        text.contains("ORDERED:") && text.contains("slide-off"),
        "{text}"
    );
    let (code, text) = run("roof", &src.replace("-9mm", "-3mm"), &[]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("step 1") && text.contains("leg ") && text.contains("pump"),
        "{text}"
    );
}

#[test]
fn example_group_and_corner() {
    let source = include_str!("../../../examples/stated_steps.datum");
    let (code, text) = run("example", source, &[]);
    assert_eq!(code, Some(0), "{text}");
    assert!(text.contains("as one unit"), "{text}");
}

#[test]
fn same_parts_swapped_cached() {
    let source = "struct Seat { d: Length } fn main() {
        process fdm;
        let base=box(10mm,10mm,1mm);
        let plate=move(box(10mm,10mm,1mm),0mm,0mm,1mm);
        let lid=move(box(10mm,10mm,1mm),0mm,0mm,2mm);
        let p=cylinder(1mm,1mm,datum_z());
        glue(provide(base.on,Seat { d:1mm },p),provide(plate.foot,Seat { d:1mm },p));
        glue(provide(plate.on,Seat { d:1mm },p),provide(lid.foot,Seat { d:1mm },p));
        emit assembly(base,steps:[plate,lid]);
    }"
    .to_string();
    let bad = source.replace("[plate,lid]", "[lid,plate]");
    for (i, (s, want)) in [(&source, 0), (&bad, 1), (&bad, 1), (&source, 0)]
        .into_iter()
        .enumerate()
    {
        let (code, text) = run("swapped", s, &[]);
        assert_eq!(code, Some(want), "{text}");
        if i >= 2 {
            assert!(
                text.lines()
                    .any(|l| l.contains("assembly `") && l.contains("reused")),
                "{text}"
            );
        }
        if want == 1 {
            assert!(
                text.contains("step 2") && !text.contains("NO-ORDER"),
                "{text}"
            );
        }
    }
}

#[test]
fn paste_spread_names_back() {
    let plain = "struct Seat { d: Length } fn main() {
        process fdm;
        let base=box(10mm,10mm,2mm);
        let pins=[move(box(2mm,2mm,2mm),i*4mm,0mm,2mm) for i in 0..2];
        for i in 0..2 {
            let at=move(cylinder(1mm,1mm,datum_z()),i*4mm,0mm,2mm);
            glue(provide(base.on, Seat { d:1mm },at),provide(pins[i].foot,Seat { d:1mm },at));
        }
        emit assembly(base, ..pins);
    }";
    let (code, text) = run("paste", plain, &[]);
    assert_eq!(code, Some(0), "{text}");
    let line = text
        .lines()
        .find(|line| line.starts_with("steps: ["))
        .expect("suggestion");
    assert!(
        line.contains("pins[0]") && line.contains("pins[1]"),
        "{text}"
    );
    let (code, text) = run("paste", &plain.replace("..pins", line), &[]);
    assert_eq!(code, Some(0), "{text}");
}

#[test]
fn same_exported_parts() {
    use std::{collections::BTreeMap, fs};
    let root = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("stated-files-{}", std::process::id()));
    fs::create_dir_all(&root).expect("dir");
    let source = root.join("machine.datum");
    let export = |case: &str, s: &str| {
        let out = root.join(case);
        fs::write(&source, s).expect("source");
        let done = Command::new(env!("CARGO_BIN_EXE_datum"))
            .arg("export")
            .arg(&source)
            .arg("-o")
            .arg(&out)
            .env("RAYON_NUM_THREADS", "2")
            .env("DATUM_GATE_CACHE", "off")
            .output()
            .expect("export");
        assert!(
            done.status.success(),
            "{}",
            String::from_utf8_lossy(&done.stderr)
        );
        let files: BTreeMap<_, _> = fs::read_dir(out)
            .expect("files")
            .map(|f| {
                let f = f.expect("file");
                (f.file_name(), fs::read(f.path()).expect("content"))
            })
            .collect();
        assert!(files.keys().any(|f| f.to_string_lossy().ends_with(".step")));
        assert!(files.keys().any(|f| f.to_string_lossy().ends_with(".stl")));
        files
    };
    let stated = include_str!("../../../examples/stated_steps.datum");
    let plain = stated.replace("steps: [cap]", "cap").replace(
        "steps: [way(head, (0mm, 0mm, -20mm), (12mm, 0mm, 0mm))]",
        "head",
    );
    let before = export("plain", &plain);
    let after = export("stated", stated);
    assert_eq!(
        before.keys().collect::<Vec<_>>(),
        after.keys().collect::<Vec<_>>()
    );
    for (name, bytes) in before {
        assert!(after[&name] == bytes, "{name:?} changed");
    }
}

#[test]
fn copies_share_bench_work() {
    let source = "struct Seat { d: Length }
    fn unit(base:Solid, x:Length) -> Part {
        let block=box(4mm,4mm,4mm);
        let cap=move(box(4mm,4mm,2mm),0mm,0mm,4mm);
        let p=cylinder(1mm,1mm,datum_z());
        glue(provide(block.top,Seat { d:1mm },p),provide(cap.under,Seat { d:1mm },p));
        glue(provide(base.on,Seat { d:1mm },move(p,x,0mm,1mm)),provide(block.at,Seat { d:1mm },p));
        return assembly(block,steps:[cap]);
    }
    fn main() {
        process fdm;
        let base=box(30mm,10mm,1mm);
        let a=unit(base,2mm);
        let b=unit(base,18mm);
        emit assembly(base,steps:[a,b]);
    }";
    let (code, text) = run("copies", source, &[]);
    assert_eq!(code, Some(0), "{text}");
    assert_eq!(text.matches("structure: stated step").count(), 3, "{text}");
}

#[test]
fn no_order_only_skips_the_unspecified_bench() {
    let source =
        include_str!("../../../examples/stated_steps.datum").replace("steps: [cap]", "cap");
    let (code, text) = run("bench", &source, &["--no-order"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(text.contains("NOT CHECKED: mounting order"), "{text}");
    let (code, text) = run("bench", &source.replace("-20mm", "20mm"), &["--no-order"]);
    assert_eq!(code, Some(1), "{text}");
    assert!(text.contains("step 1") && text.contains("leg 1"), "{text}");
}

#[test]
fn a_turn_before_the_corner() {
    let s = include_str!("../../../examples/stated_steps.datum").replace(
        "(0mm, 0mm, -20mm), (12mm, 0mm, 0mm)",
        "((0mm, 0mm, -20mm), (0deg, 0deg, 90deg)), (12mm, 0mm, 0mm), (0mm, 0mm, -6mm)",
    );
    let (code, text) = run("turn", &s, &[]);
    assert_eq!(code, Some(0), "{text}");
    assert!(text.contains("90.000000°"), "{text}");
}

#[test]
fn the_frame_bond_waits_for_the_outer_group() {
    let source = include_str!("../../../examples/stated_steps.datum").replace(
        "let head = assembly(block, steps: [cap]);",
        "let cartridge = assembly(block, steps: [cap]);
         let lug = move(box(2mm,4mm,3mm),26mm,10mm,3mm);
         glue(provide(block.l,Seat { d: 2mm },foot),provide(lug.l,Seat { d:2mm },foot));
         let head = assembly(cartridge,steps: [way(lug,(-10mm,0mm,0mm))]);",
    );
    let (code, text) = run("frame", &source, &[]);
    assert_eq!(code, Some(0), "{text}");
    let units: Vec<_> = text.lines().filter(|l| l.contains("as one unit")).collect();
    assert_eq!(units.len(), 2, "{text}");
    assert!(
        !units[0].contains("`base`") && !units[0].contains("moving along"),
        "{text}"
    );
    assert!(units[1].contains("`base`"), "{text}");
    assert!(
        text.lines().any(|l| l.contains("head/lug")
            && l.contains("Bond")
            && l.contains("head/cartridge/block")),
        "{text}"
    );
}

#[test]
fn listed_root_keeps_its_order() {
    // The approach goes from below through both 10 mm blocks.
    let src = "struct S { d: Length } fn main() {
        process fdm;
        let a=box(10mm,10mm,10mm);
        let b=move(box(10mm,10mm,10mm),0mm,0mm,10mm);
        let at=cylinder(1mm,1mm,datum_z());
        glue(provide(a.top,S {d:1mm},at),provide(b.foot,S {d:1mm},at));
        let base=move(union(a,b),1mm,0mm,0mm);
        let wall=move(box(10mm,10mm,2mm),1mm,0mm,20mm);
        glue(provide(base.on,S {d:1mm},at),provide(wall.on,S {d:1mm},at));
        emit assembly(base,steps:[way(wall,(0mm,0mm,10mm))]);
    }";
    for flags in [&[][..], &["--no-order"]] {
        let (code, text) = run("listed", src, flags);
        assert!(
            code == Some(1) && text.contains("E0615") && text.contains("wall"),
            "{text}"
        );
        let (code, text) = run(
            "listed",
            &src.replace(",0mm,10mm))]", ",0mm,-10mm))]"),
            flags,
        );
        assert!(
            code == Some(0) && !text.contains("NOT CHECKED: mounting order"),
            "{text}"
        );
    }
}

#[test]
fn orphaned_order_is_an_error() {
    let (code,text)=run("orphan","fn main(){process fdm; let a=box(5mm,5mm,5mm); let b=box(2mm,2mm,2mm); let unused=assembly(a,steps:[b]); emit a;}",&[]);
    assert!(code == Some(1) && text.contains("E0617"), "{text}");
}

fn cartridge(plate_bought: bool, tail: &str) -> String {
    let mut src = BOLTS.split("    glue(").next().expect("plates").to_string();
    if plate_bought {
        src = src
            .replace("    let plate = cut(", "    let plate = reference(cut(")
            .replace("0mm)));\n    let lid", "0mm))));\n    let lid");
    }
    src.push_str(tail);
    src.push_str("\n}");
    src
}

#[test]
fn bought_plate_carries_its_bolt_heads() {
    // At Z=16 the carriage (top 15) clears the lip. The M3 heads reach Z=18.5.
    let src = cartridge(
        true,
        "let frame=move(box(3mm,10mm,4mm),-14mm,-5mm,16mm);
        glue(provide(frame.s,Seat { d:1mm },seat),provide(base.s,Seat { d:1mm },seat));
        let cart=assembly(base,steps:[plate]);
        emit assembly(frame,steps:[way(cart,(40mm,0mm,0mm))]);",
    );
    let (code, text) = run("bought-heads", &src, &[]);
    assert!(
        code == Some(1) && text.contains("E0615") && text.contains("frame"),
        "{text}"
    );
    let (code, text) = run("bought-heads", &src.replace("-5mm,16mm", "-5mm,20mm"), &[]);
    assert_eq!(code, Some(0), "{text}");
}

#[test]
fn slider_cannot_borrow_a_bench_bolt() {
    // Slider at X=25 travels past the heads at X=0 and 12, 1 mm above the plate.
    let src = cartridge(
        false,
        "let frame=move(box(40mm,20mm,2mm),-8mm,-10mm,-2mm);
       let slider=move(box(2mm,2mm,2mm),25mm,-1mm,16mm);
       glue(provide(frame.s,Seat { d:1mm },seat),provide(base.s,Seat { d:1mm },seat));
       glue(provide(frame.t,Seat { d:1mm },seat),provide(slider.s,Seat { d:1mm },seat));
       let head=assembly(base,steps:[plate]);
       emit assembly(frame,steps:[head,way(slider,(40mm,0mm,0mm))]);",
    );
    let (code, text) = run("no-borrow", &src, &[]);
    assert!(
        code == Some(1) && text.contains("step 2") && text.contains("M3"),
        "{text}"
    );
    let (code, text) = run("no-borrow", &src.replace("-1mm,16mm", "-1mm,20mm"), &[]);
    assert_eq!(code, Some(0), "{text}");
}

#[test]
fn turning_above_a_plane_is_not_a_measured_hit() {
    // All rotations are about Z. The bottom never drops below the top of the base.
    let src = "struct S { d:Length } fn main() {
        process fdm;
        let a=box(10mm,10mm,1mm);
        let b=move(box(2mm,2mm,2mm),4mm,4mm,1mm);
        let p=cylinder(1mm,1mm,datum_z());
        glue(provide(a.top,S{d:1mm},p),provide(b.foot,S{d:1mm},p));
        emit assembly(a,steps:[way(b,((0mm,0mm,-5mm),(0deg,0deg,90deg)))]);
    }";
    let (code, text) = run("turn-plane", src, &[]);
    assert!(code == Some(0) && !text.contains("E0615"), "{text}");
}

const QUARTER: &str = include_str!("fixtures/stated/quarter_turn.datum");
#[test]
fn the_approach_has_the_thread_entry_angle() {
    // At 1 mm pitch, 4.25 mm engaged is four whole turns and 90 degrees.
    let (code, text) = run("quarter", QUARTER, &[]);
    assert_eq!(code, Some(0), "{text}");
    let line = text
        .lines()
        .find(|s| s.contains("lines up the threads"))
        .expect("thread approach");
    assert_eq!(line.matches("90.000000°").count(), 2, "{line}");
}

#[test]
fn the_turn_uses_the_moving_box_centre() {
    // The coaxial M6 head and thread are both centred at (10,10) in the plate.
    let src = QUARTER.replace("(30mm,0mm,0mm)", "((30mm,0mm,0mm),(0deg,0deg,90deg))");
    let (code, text) = run("pivot", &src, &[]);
    assert_eq!(code, Some(0), "{text}");
    let line = text
        .lines()
        .find(|s| s.contains("lines up the threads"))
        .expect("thread approach");
    assert!(line.contains("through (10.000000, 10.000000,"), "{line}");
}

#[test]
fn the_bench_bolts_go_between_the_two_moves() {
    // The plate is inside the cartridge. The screws join it to the head base.
    let src = cartridge(
        false,
        "let frame=move(box(40mm,20mm,2mm),-8mm,-10mm,-2mm);
       glue(provide(frame.s,Seat { d:1mm },seat),provide(base.s,Seat { d:1mm },seat));
       glue(provide(plate.s,Seat { d:1mm },seat),provide(lid.s,Seat { d:1mm },seat));
       let cart=assembly(plate,steps:[lid]);
       let head=assembly(base,steps:[cart]);
       emit assembly(frame,steps:[head]);",
    )
    .replace("-8mm, -10mm, 23mm", "23mm, -10mm, 23mm");
    let (code, text) = run("two-moves", &src, &[]);
    assert_eq!(code, Some(0), "{text}");
    let moves: Vec<_> = text.match_indices("as one unit").map(|(i, _)| i).collect();
    let bolt = text.find("Put in 2 x").expect("paired bolts");
    assert!(matches!(&moves[..],[a,b] if *a<bolt && bolt<*b), "{text}");
}

#[test]
fn steps_argument_accepts_postfix_expressions() {
    let source = "fn make(steps:Count)->Solid {return box(steps*1mm,1mm,1mm);}
        fn main(){process fdm;emit make(steps:[2,3][0]);}";
    let (code, text) = run("postfix", source, &[]);
    assert_eq!(code, Some(0), "{text}");
}

#[test]
fn a_computed_step_list() {
    let s = include_str!("../../../examples/stated_steps.datum")
        .replace("steps: [cap]", "steps: [[cap]][0]");
    let (code, text) = run("computed-step-list", &s, &[]);
    assert_eq!(code, Some(0), "{text}");
}

#[test]
fn the_covered_bench_is_open_when_skipped() {
    // At 23 mm the lid leaves the heads free but covers both tool paths.
    let src = BOLTS.replace(
        "emit assembly(base, plate, lid);",
        "let frame=move(box(40mm,20mm,2mm),-8mm,-10mm,-2mm);
         glue(provide(frame.s,Seat { d:1mm },seat),provide(base.s,Seat { d:1mm },seat));
         let bench=assembly(base,plate,lid);
         emit assembly(frame,steps:[bench]);",
    );
    let (code, text) = run("covered-bench", &src, &["--no-order", "--brief"]);
    assert!(
        code == Some(0) && text.contains("NOT CHECKED: tool access"),
        "{text}"
    );
    let (code, text) = run(
        "covered-bench",
        &src.replace("3.6mm", "2mm"),
        &["--no-order"],
    );
    assert_eq!(code, Some(1), "{text}");
}
#[test]
fn a_tipping_nut_does_not_need_a_straight_slot() {
    // The slot is 6 mm wide. The nut is 5 mm thick, 16 mm across.
    let (code, text) = run(
        "nut-slot",
        include_str!("fixtures/hardware/nut_through_a_slot.datum"),
        &["--no-order"],
    );
    assert!(
        code == Some(0) && text.contains("NOT CHECKED: mounting order"),
        "{text}"
    );
}

#[test]
fn the_skipped_order_survives_a_failed_bolt() {
    // A 6 mm bolt cannot get through 7 mm of plate and a 0.5 mm washer.
    let bad = BOLTS.replace("M3, 12", "M3, 6");
    for _ in 0..2 {
        let (code, text) = run("short-open", &bad, &["--no-order", "--json"]);
        assert_eq!(code, Some(1), "{text}");
        let records: Vec<serde_json::Value> = text
            .lines()
            .filter_map(|s| serde_json::from_str(s).ok())
            .collect();
        assert!(
            records
                .iter()
                .any(|v| v["check"] == "mounting order" && v["status"] == "not_checked"),
            "{text}"
        );
        let open = records
            .iter()
            .filter(|v| v["status"] == "not_checked")
            .count();
        assert_eq!(
            records.last().expect("result")["not_checked"],
            open,
            "{text}"
        );
    }
}

#[test]
fn the_screw_turns_aside_when_the_thread_is_free() {
    // At disengagement the 3 mm head ends at 8+4.25+3=15.25 mm.
    let src=QUARTER.replace("box(20mm,20mm,8mm)",
        "fuse(box(20mm,20mm,8mm),move(box(2mm,20mm,19mm),18mm,0mm,0mm),move(box(18mm,20mm,2mm),2mm,0mm,17mm))");
    let (code, text) = run("screw-roof", &src, &[]);
    assert_eq!(code, Some(0), "{text}");
    assert!(text.contains("4.250000) mm at"), "{text}");
    let (code, text) = run("screw-roof", &src.replace("0mm,17mm", "0mm,14mm"), &[]);
    assert_eq!(code, Some(1), "{text}");
}

#[test]
fn no_suggestion_repeats_a_call_or_loses_the_base() {
    let source = "struct S { d: Length }
      fn stack(base:Solid) -> [Solid] {
        let p=cylinder(1mm,1mm,datum_z());
        let plate=move(box(10mm,10mm,1mm),0mm,0mm,1mm);
        let lid=move(box(10mm,10mm,1mm),0mm,0mm,2mm);
        glue(provide(base.on,S {d:1mm},p),provide(plate.foot,S {d:1mm},p));
        glue(provide(plate.on,S {d:1mm},p),provide(lid.foot,S {d:1mm},p));
        return [plate,lid];
      }
      fn main(){process fdm; let base=box(10mm,10mm,1mm);
      emit assembly(base,..stack(base));}";
    for (s, why) in [
        (source.to_string(), "call"),
        (
            source.replace(
                "emit assembly(base,..stack(base));",
                "let members=concat([base],stack(base)); emit assembly(..members);",
            ),
            "base",
        ),
    ] {
        let (code, text) = run("no-repeat", &s, &[]);
        assert_eq!(code, Some(0), "{text}");
        assert!(
            !text.contains("steps: [")
                && text
                    .lines()
                    .any(|l| l.starts_with("steps: cannot express") && l.contains(why)),
            "{text}"
        );
    }
}

#[test]
fn the_hinge_cannot_be_pasted_as_steps() {
    let source = include_str!("../../../examples/printed_living_hinge.datum");
    let (code, text) = run("hinge", source, &["--no-order", "--brief"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.contains("a living hinge is printed with both halves")
            && !text.contains("steps: [")
            && !text.contains("NOT CHECKED: mounting order"),
        "{text}"
    );
}

#[test]
fn way_is_local_to_its_module() {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("way-module-{}", std::process::id()));
    let lib = dir.join("pieces");
    std::fs::create_dir_all(&lib).expect("module");
    std::fs::write(
        lib.join("parts.datum"),
        "pub fn way(d:Length)->Solid{return box(d,d,d);} pub fn tile()->Solid{return way(3mm);}",
    )
    .expect("parts");
    let file = dir.join("main.datum");
    let program = r#"import "./pieces";
        fn way(n:Count)->Solid{return box(n*1mm,2mm,2mm);}
        fn main(){process fdm; let a=way(2); let b=pieces::tile(); let c=pieces::way(4mm);
          emit assembly(a,steps:[b,c,way(5)]);}"#;
    std::fs::write(&file, program).expect("main");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("check")
        .arg(&file)
        .output()
        .expect("check");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let (code, text) = run(
        "builtin-way",
        include_str!("../../../examples/stated_steps.datum"),
        &[],
    );
    assert!(
        code == Some(0) && text.contains("through these poses"),
        "{text}"
    );
}

#[test]
fn translated_bolted_copies_share_the_bench() {
    // Two outer moves and one distinct plate move. Both pairs of screws must still be fitted.
    let src=cartridge(false,"glue(provide(frame.s,Seat { d:1mm },move(seat,x,0mm,0mm)),provide(base.s,Seat { d:1mm },seat));
      return assembly(base,steps:[plate]);")
      .replace("fn main() {","fn pack(frame:Solid,x:Length)->Part {")
      .replace("process fdm;","")+
      "fn main(){process fdm;
       let frame=move(box(60mm,20mm,2mm),-8mm,-10mm,-2mm);
       let a=pack(frame,0mm);let b=pack(frame,32mm);
       emit assembly(frame,steps:[a,b]);}";
    let (code, text) = run("bolted-copies", &src, &[]);
    assert_eq!(code, Some(0), "{text}");
    assert_eq!(text.matches("structure: stated step").count(), 3, "{text}");
    assert_eq!(text.matches("Put in 2 x").count(), 2, "{text}");
}

#[test]
fn the_tab_hits_the_guard_only_at_the_thread_entry_angle() {
    // At 4.25 turns a +X tab extends from Y=10 to Y=20. The head only reaches Y=15.
    let src = "struct S { d:Length }\n".to_string()
        + &QUARTER
            .replace(
                "let bolt=fuse(",
                "let tab=move(box(10mm,2mm,2mm),0mm,-1mm,-2mm); let bolt=fuse(tab,",
            )
            .replace(
                "emit assembly(base,steps:[way",
                "let guard=move(box(3mm,2mm,2mm),-12mm,17mm,12.5mm);
            let p=cylinder(1mm,1mm,datum_z());
            glue(provide(base.s,S{d:1mm},p),provide(guard.s,S{d:1mm},p));
            emit assembly(base,steps:[guard,way",
            );
    let (code, text) = run("tab", &src, &[]);
    assert!(
        code == Some(1) && text.contains("E0615") && text.contains("guard"),
        "{text}"
    );
    let (code, text) = run("tab", &src.replace("17mm,12.5mm", "1mm,12.5mm"), &[]);
    assert_eq!(code, Some(0), "{text}");
}

fn with_disc(body: &str) -> String {
    include_str!("../../../examples/disc_spring.datum").replace("return assembly(base, lid);", body)
}

#[test]
fn the_spring_order_survives_relisting_each_copy() {
    let source = with_disc(
        "let tag=move(box(2mm,2mm,2mm),20mm,0mm,-5mm);
         let pad=move(box(2mm,2mm,2mm),20mm,0mm,-7mm);
         glue(provide(tag.p,Seat {d:1mm},origin), provide(pad.t,Seat {d:1mm},origin));
         let foot=move(union(tag,pad),1mm,0mm,0mm);
         glue(provide(base.t,Seat {d:1mm},origin),provide(foot.f,Seat {d:1mm},origin));
         return assembly(base,steps:[bias,lid,foot]);",
    )
    .replace(
        "emit spring_fixture();",
        "let first=spring_fixture(); let second=spring_fixture(); emit first; emit second;",
    );
    for flags in [&[][..], &["--no-order"]] {
        let (code, text) = run("disc-copies", &source, flags);
        assert_eq!(code, Some(0), "{text}");
        for site in [0, 1] {
            assert!(text.contains(&format!("Seat spring #{site}")), "{text}");
        }
        assert!(
            !text.contains("steps:") && !text.contains("NOT CHECKED: mounting order"),
            "{text}"
        );
    }
}

#[test]
fn skipping_search_still_installs_a_spring() {
    for source in [
        with_disc("return assembly(base, lid);"),
        with_disc("return assembly(base,steps:[bias,lid]);"),
    ] {
        let (code, ordinary) = run("disc-order", &source, &[]);
        let (skipped, text) = run("disc-order", &source, &["--no-order"]);
        assert_eq!(code, Some(0), "{ordinary}");
        assert_eq!(skipped, code, "{text}");
        assert!(
            text.contains("Seat spring #0") && !text.contains("NOT CHECKED: mounting order"),
            "{text}"
        );
    }
}

fn disc_tab(shape: &str, leg: &str) -> String {
    with_disc(&format!(
        "let tab={shape};
        glue(provide(base.t,Seat {{d:1mm}},origin),provide(tab.b,Seat {{d:1mm}},origin));
        return assembly(base,steps:[bias,lid,way(tab,{leg})]);"
    ))
}

#[test]
fn a_turn_past_a_spring_uses_the_moving_centre() {
    // The 2 mm cube centred on (39,6,1) turns about Z as it comes down.
    let src = disc_tab(
        "move(box(2mm,2mm,2mm),38mm,5mm,0mm)",
        "((0mm,0mm,-5mm),(0deg,0deg,90deg))",
    );
    let (code, text) = run("disc-turn", &src, &[]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.contains("through (39.000000, 6.000000, 1.000000)")
            && text.contains("90.000000° about (0.000000, 0.000000, -1.000000)"),
        "{text}"
    );
}

#[test]
fn a_spring_box_is_not_a_measured_overlap() {
    // The tab crosses the spring box between the two seats. At x=0 it
    // leaves 18 mm to the post and at least 0.5 mm to each rigid seat.
    let src = disc_tab("move(box(1mm,1mm,0.5mm),0mm,38mm,0.5mm)", "(0mm,40mm,0mm)");
    let (code, text) = run("disc-envelope", &src, &[]);
    assert!(
        code == Some(3)
            && text.contains("step 3")
            && text.contains("spring envelope")
            && !text.contains("E0615"),
        "{text}"
    );
    let hit = src.replace("0mm,38mm,0.5mm", "20mm,38mm,0.5mm");
    let (code, text) = run("disc-hit", &hit, &[]);
    assert!(
        code == Some(1) && text.contains("step 3") && text.contains("E0615"),
        "{text}"
    );
}

#[test]
fn a_spring_suggestion_needs_a_base_and_a_site_in_scope() {
    for (src, why) in [
        (
            with_disc("let parts=[base,lid]; return assembly(..parts);"),
            "base",
        ),
        (
            with_disc("return assembly(base,lid);")
                .replace("let bias = spring", "spring")
                .replace("obligation(spring_force(bias) >= 1000N, fdm);", ""),
            "binding",
        ),
    ] {
        let (code, text) = run("disc-source", &src, &[]);
        assert_eq!(code, Some(0), "{text}");
        assert!(
            !text.contains("steps: [")
                && text
                    .lines()
                    .any(|l| l.starts_with("steps: cannot express") && l.contains(why)),
            "{text}"
        );
    }
}

#[test]
fn the_bench_bolts_stay_in_after_a_spring_is_loaded() {
    // At x=60 and 72 the screw heads project above the plate from z=15 to 18.5.
    let disc = include_str!("../../../examples/disc_spring.datum")
        .split_once("let floor =")
        .expect("floor")
        .1
        .split_once("    obligation(")
        .expect("spring")
        .0
        .replace("base", "stand")
        .replace("lid", "cap");
    let source = cartridge(
        false,
        &format!(
            "let gap=1.5mm; let floor ={disc}
        let off=move(origin,60mm,0mm,0mm);
        glue(provide(stand.s,Seat {{d:1mm}},off),provide(base.s,Seat {{d:1mm}},origin));
        let slider=move(box(2mm,2mm,2mm),85mm,-1mm,16mm);
        glue(provide(stand.t,Seat {{d:1mm}},origin),provide(slider.s,Seat {{d:1mm}},origin));
        let head=assembly(base,steps:[plate]);
        emit assembly(stand,steps:[bias,cap,head,way(slider,(40mm,0mm,0mm))]);"
        ),
    );
    let (code, text) = run("disc-bolts", &source, &[]);
    assert!(
        code == Some(1) && text.contains("E0615") && text.contains("step 4") && text.contains("M3"),
        "{text}"
    );
    let clear = source.replace("-1mm,16mm", "-1mm,20mm");
    let (code, text) = run("disc-bolts", &clear, &["--no-order"]);
    assert_eq!(code, Some(0), "{text}");
    let bolts = text.find("Put in 2 x").expect("both bolts");
    assert!(
        bolts < text.find("as one unit").expect("group arrives"),
        "{text}"
    );
}
