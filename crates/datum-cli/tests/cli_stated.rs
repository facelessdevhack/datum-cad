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
            if case == "swapped" || case == "copies" {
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
