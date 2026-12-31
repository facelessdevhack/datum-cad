use std::process::Command;

fn examine(design: &str, action: &str) -> (i32, String) {
    let path = format!(
        "{}/tests/fixtures/link_review/{design}.datum",
        env!("CARGO_MANIFEST_DIR")
    );
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([action, &path, "--json"])
        .env("RAYON_NUM_THREADS", "2")
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let text = String::from_utf8_lossy(&out.stdout).into_owned();
    (out.status.code().expect("normal exit"), text)
}

fn assumed(text: &str, what: &str) {
    let rows: Vec<_> = text.lines().filter(|l| l.contains(what)).collect();
    assert!(
        !rows.is_empty() && rows.iter().all(|l| l.contains("\"basis\":\"assumed\"")),
        "{rows:?}"
    );
}

#[test]
fn p3_floor_is_not_a_lateral_clamp() {
    // The floor leaves both in-plane translations and spin free.
    let (_, text) = examine("rest-bypass", "assembly");
    assumed(&text, "\"kind\":\"retention\"");
    assumed(&text, "\"kind\":\"motion\"");
}

#[test]
fn p4_r4_rigid_tie_controls_the_second_pivot() {
    // With no tie the upper lever could turn independently.
    let (_, text) = examine("rigid-loop", "assembly");
    assumed(&text, "\"kind\":\"motion\"");
}

#[test]
fn p5_push_depends_on_both_jaws() {
    let (rc, text) = examine("assumed-stop", "verify");
    assert_eq!(rc, 0, "{text}");
    assert!(text.contains("stops after"), "{text}");
    assert!(text.contains("of 5 drives, not all combinations"), "{text}");
    assumed(&text, "stops after");
}

#[test]
fn p6_reaction_requires_the_cap() {
    let (_, text) = examine("spring-assumed", "verify");
    // The spring cannot react its load through a cap held by assumption alone.
    assumed(&text, "\"check\":\"obligation\"");
}

const LID: &str = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let base = box(8mm,6mm,2mm);
    let lid = move(box(8mm,6mm,1mm),0mm,0mm,3mm);
    let m = cylinder(1mm,1mm,datum_z());
    let a = provide(base.seat, Fit { d: 1mm },m);
    let b = provide(lid.face, Fit { d: 1mm },m);
    assume(link(a,b), "magnet");
    emit assembly(base,lid);
}
"#;

fn run(dir: &std::path::Path, code: &str, args: &[&str]) -> (i32, String) {
    std::fs::write(dir.join("main.datum"), code).expect("fixture");
    let r = Command::new(env!("CARGO_BIN_EXE_datum"))
        .current_dir(dir)
        .env("RAYON_NUM_THREADS", "2")
        .env("DATUM_GATE_CACHE", dir.join("cache"))
        .env(
            "DATUM_ASSEMBLY_PROFILE",
            if args.contains(&"fusion") { "1" } else { "0" },
        )
        .arg(args[0])
        .arg("main.datum")
        .args(&args[1..])
        .output()
        .expect("run");
    (
        r.status.code().expect("exit"),
        format!(
            "{}{}",
            String::from_utf8_lossy(&r.stdout),
            String::from_utf8_lossy(&r.stderr)
        ),
    )
}

#[test]
fn r1_fem_before_writes() {
    let source = r#"
fn main() {
    process fdm { infill: 1.0 };
    let body = box(60mm,10mm,10mm);
    body.material = petg;
    let root = move(box(1mm,20mm,20mm),-1mm,-5mm,-5mm);
    let tip = move(box(1mm,20mm,20mm),60mm,-5mm,-5mm);
    let bend = load_case(body,[fixture(root)],[force(tip,(0N,0N,-50N))]);
    obligation(safety_factor(body,bend) >= 1.1,fdm);
    emit body;
}
"#;
    let dir = tempfile::tempdir().expect("directory");
    for (cmd, opt, path) in [
        ("export", "-o", "parts"),
        ("build", "-o", "beam.step"),
        ("assembly", "--bodies", "bodies"),
    ] {
        let (rc, text) = run(dir.path(), source, &[cmd, "--proven", opt, path]);
        assert_eq!(rc, 3, "{text}");
        assert!(
            !dir.path().join(path).exists(),
            "{cmd} wrote before FEM: {text}"
        );
    }
}

#[test]
fn r1_laser_volume_before_writes() {
    // 10 x 10 x 2 = 200 mm³, twice the allowed volume.
    let src="fn main() { process laser_cut { kerf: 0.16mm }; let p = box(10mm,10mm,2mm); obligation(volume(p) <= 100mm * 1mm * 1mm,laser_cut); emit p; }";
    let dir = tempfile::tempdir().expect("directory");
    let (rc, text) = run(dir.path(), src, &["export", "--proven", "-o", "plates"]);
    assert_eq!(rc, 1, "{text}");
    assert!(
        text.contains("volume") && !dir.path().join("plates").exists(),
        "{text}"
    );
    let (rc, text) = run(
        dir.path(),
        &src.replace("100mm", "201mm"),
        &["export", "--proven", "-o", "plates"],
    );
    assert_eq!(rc, 0, "{text}");
    assert!(dir.path().join("plates/p.svg").is_file() && dir.path().join("plates/p.dxf").is_file());
}

#[test]
fn r1_draw_honors_project() {
    let dir = tempfile::tempdir().expect("directory");
    std::fs::write(dir.path().join("datum.toml"), "[check]\nproven=true\n").expect("project");
    let (rc, text) = run(dir.path(), LID, &["draw", "-o", "out.svg"]);
    assert_eq!(rc, 3, "{text}");
    assert!(
        text.contains("magnet") && !dir.path().join("out.svg").exists(),
        "{text}"
    );
}

#[test]
fn r2_proven_sweeps_an_ordinary_rail() {
    // At -2 mm the lid occupies Z=1..2 inside the base, sharing 48 mm³.
    let src = LID.replace("assume(link(a,b), \"magnet\");", "rail(a,b,-2mm,0mm);");
    let dir = tempfile::tempdir().expect("directory");
    let (rc, text) = run(
        dir.path(),
        &src,
        &["export", "--proven", "--brief", "--json", "-o", "parts"],
    );
    assert_eq!(rc, 1, "{text}");
    assert!(
        text.contains("motion") && !dir.path().join("parts").exists(),
        "{text}"
    );
}

#[test]
fn r3_collision_beats_the_open_point() {
    // 8 x 6 x 0.5 = 24 mm³.
    let dir = tempfile::tempdir().expect("directory");
    let (rc, text) = run(
        dir.path(),
        &LID.replace("0mm,3mm", "0mm,1.5mm"),
        &["assembly", "--proven", "-o", "out.step"],
    );
    assert_eq!(rc, 1, "{text}");
    assert!(
        text.contains("colli") && text.contains("magnet") && !dir.path().join("out.step").exists(),
        "{text}"
    );
}

#[test]
fn p1_initial_overlap_is_not_a_stop() {
    // At X = +2 the pin clears the initial 0.01 mm overlap completely.
    let (rc, text) = examine("overlap", "verify");
    assert_eq!(rc, 1, "{text}");
    assert!(text.contains("+x") && text.contains("went 2 mm"), "{text}");
}

#[test]
fn p7_fitted_screw_heads_hold_the_pin() {
    // 3.2 mm centre offset - 2.75 mm head radius - 0.25 mm half width.
    let (rc, text) = examine("bolt-stop", "verify");
    assert_eq!(rc, 0, "{text}");
    play(&text, 0.2);
}

fn play(text: &str, expected: f64) {
    let measured = text
        .split("stops after at most ")
        .nth(1)
        .and_then(|s| s.split_once(' '))
        .and_then(|(v, _)| v.parse::<f64>().ok());
    assert!(
        measured.is_some_and(|x| (x - expected).abs() <= 0.01),
        "{text}"
    );
}

#[test]
fn p2_cross_loses_the_corner() {
    // At X=Y=4 the pin's nearer edges are both at 3.75, outside the 1 mm half-width bars.
    let (rc, text) = examine("corner", "verify");
    assert_eq!(rc, 1, "{text}");
    assert!(
        text.contains("went 2 mm") && text.contains("slide_x") && text.contains("slide_y"),
        "{text}"
    );
}

fn flush_slot(name: &str, width: f64) {
    let (rc, text) = examine(name, "verify");
    assert_eq!(rc, 0, "{text}");
    play(&text, (width - 1.) / 2.);
}

#[test]
fn p8_flush_floor_does_not_count_as_a_wall() {
    flush_slot("flush", 3.4);
}

#[test]
fn p8_narrow_slot_measures_the_actual_play() {
    flush_slot("flush-narrow", 1.3);
}

#[test]
fn r6_fusion_returns_the_open_points_from_its_worker() {
    let dir = tempfile::tempdir().expect("directory");
    let src = LID
        .replace("fn main() {", "fn product() -> Part {")
        .replace("process fdm;", "")
        .replace("emit assembly", "return assembly")
        + "\nfn main(){process fdm;emit product();}";
    let files = || {
        std::fs::read_dir(dir.path().join("parts"))
            .expect("Fusion files")
            .map(|entry| {
                let e = entry.expect("entry");
                (e.file_name(), std::fs::read(e.path()).expect("read output"))
            })
            .collect::<std::collections::BTreeMap<_, _>>()
    };
    let mut previous = None;
    for (attempt, proven) in [false, true, true].into_iter().enumerate() {
        let mut args = vec![
            "export", "--target", "fusion", "-o", "parts", "--brief", "--json",
        ];
        if proven {
            args.push("--proven");
        }
        let (rc, text) = run(dir.path(), &src, &args);
        assert_eq!(rc, if proven { 3 } else { 0 }, "{text}");
        if attempt == 2 && cfg!(unix) {
            assert!(text.contains("link and assumption checks reused"), "{text}");
        }
        let current = files();
        assert!(!current.is_empty());
        if let Some(before) = &previous {
            assert_eq!(&current, before);
        }
        previous = Some(current);
        assert!(
            text.contains("\"assumed\":1") && text.contains("magnet"),
            "{text}"
        );
    }
}

#[test]
fn r7_even_unmeasured_requirements_are_open() {
    let dir = tempfile::tempdir().expect("directory");
    // A 1000 mm³ cube needs a measurement to refuse the 900 mm³ requirement.
    let cube="fn main(){process fdm; let b=box(10mm,10mm,10mm); obligation(volume(b)<=900mm*1mm*1mm,fdm); emit b;}";
    let apart = LID.replace("emit assembly(base,lid);", "emit base;emit lid;");
    for src in [cube, &apart] {
        for cmd in ["check", "build"] {
            let (rc, text) = run(dir.path(), src, &[cmd, "--brief", "--json"]);
            assert_eq!(rc, 0, "{text}");
            assert!(text.contains("\"not_checked\":1"), "{text}");
        }
    }
}

#[test]
fn r5_two_complementary_links_locate_a_body() {
    let dir = tempfile::tempdir().expect("directory");
    let src = LID.replace(
        "assume(link(a,b), \"magnet\");",
        "link(a,b,slide_x()); link(a,b,slide_y());",
    );
    let (rc, text) = run(dir.path(), &src, &["check"]);
    assert_eq!(rc, 0, "{text}");
    let (rc, text) = run(dir.path(), &src.replace("slide_y", "slide_x"), &["check"]);
    assert_eq!(rc, 1, "{text}");
    assert!(text.contains("E0636"), "{text}");
}

#[test]
fn r4_parallel_rails_share_the_rigid_links_basis() {
    // At 3 mm the gate can only follow the pusher through the tie.
    let src = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let base = box(8mm,6mm,2mm);
    let pusher = move(box(2mm,4mm,2mm),0mm,0mm,3mm);
    let gate = move(box(2mm,4mm,2mm),4mm,0mm,3mm);
    let m = cylinder(1mm,1mm,datum_z());
    let a = provide(base.first, Fit { d: 1mm },m);
    let b = provide(pusher.b, Fit { d: 1mm },m);
    let c = provide(base.second, Fit { d: 1mm },m);
    let d = provide(gate.d, Fit { d: 1mm },m);
    rail(a,b,0mm,3mm,0mm);
    rail(c,d,0mm,3mm);
    assume(link(b,d),"pusher carries gate");
    emit assembly(base,pusher,gate);
}
"#;
    let dir = tempfile::tempdir().expect("directory");
    let (_, text) = run(dir.path(), src, &["assembly", "--json"]);
    assumed(&text, "\"kind\":\"motion\"");
}

#[test]
fn p3_independent_complete_hold_still_counts() {
    let source = include_str!("fixtures/link_review/rest-bypass.datum")
        .replace("rest(fa,bb)", "glue(fa,bb)");
    let dir = tempfile::tempdir().expect("directory");
    let (rc, text) = run(dir.path(), &source, &["assembly", "--json"]);
    assert_eq!(rc, 0, "{text}");
    assert!(
        text.lines()
            .any(|l| l.contains("\"kind\":\"retention\"") && l.contains("\"basis\":\"proven\"")),
        "{text}"
    );
}

#[test]
fn p5_separately_moving_jaws_are_not_stops() {
    let (rc, text) = examine("unrelated-stops", "verify");
    assert_eq!(rc, 1, "{text}");
    assert!(text.contains("went 2 mm"), "{text}");
}

#[test]
fn skipped_order_and_covered_tools_block_strict_writes() {
    let dir = tempfile::tempdir().expect("directory");
    let bolts = include_str!("fixtures/stated/bolts.datum");
    // A lid blocks the two M3 screws. Without the order both tool paths are open.
    for extra in [&[][..], &["-o", "out.step"]] {
        let mut args = vec!["assembly", "--no-order", "--proven", "--json"];
        args.extend(extra);
        let (rc, text) = run(dir.path(), bolts, &args);
        assert_eq!(rc, 3, "{text}");
        assert!(
            text.contains("mounting order") && text.contains("tool access"),
            "{text}"
        );
        assert!(text.contains("\"not_checked\":3"), "{text}");
        assert!(!dir.path().join("out.step").exists());
    }
}

#[test]
fn stated_order_and_swept_gap_need_the_assumed_hold() {
    let dir = tempfile::tempdir().expect("directory");
    let src = LID.replace("assembly(base,lid)", "assembly(base, steps: [lid])");
    let (rc, text) = run(dir.path(), &src, &["assembly", "--json"]);
    assert_eq!(rc, 0, "{text}");
    assumed(&text, "\"check\":\"insertion order\"");
    // At 33 mm travel the 12 mm table at z=5 just touches the cap at 50.
    // The position of that cap rests entirely on the magnet.
    let src = include_str!("fixtures/requirements/walls.datum")
        .replace("glue(", "assume(link(")
        .replace("mark(50mm)));", "mark(50mm))), \"magnet\");")
        .replace("table, walls", "table, cap");
    for action in ["verify", "assembly"] {
        let (rc, text) = run(dir.path(), &src, &[action, "--json"]);
        assert_eq!(rc, 0, "{text}");
        assumed(&text, "\"check\":\"obligation\"");
    }
}

#[test]
fn a_sampled_requirement_counts_once_even_on_replay_and_refuses_a_file() {
    let dir = tempfile::tempdir().expect("directory");
    // Over 1 mm of travel the cap stays at least 32 mm away. The sum is sampled.
    let src = include_str!("fixtures/requirements/walls.datum")
        .replace("33mm, 0mm", "1mm, 0mm")
        .replace(
            "clearance(table, walls) >= 0mm",
            "clearance(table, cap) + 1mm > 0.5mm",
        );
    for args in [
        &["assembly", "--json"][..],
        &["assembly", "--json", "--proven"],
        &["build", "--json", "--proven", "-o", "out.step"],
    ] {
        let (rc, text) = run(dir.path(), &src, args);
        assert_eq!(rc, if args.contains(&"--proven") { 3 } else { 0 }, "{text}");
        assert!(text.contains("\"tested\":1"), "{text}");
        assert!(!dir.path().join("out.step").exists());
    }
}

#[test]
fn always_keeps_each_coordinate_of_one_link() {
    // At -0.75 mm on Z the initial 1 mm clearance is 0.25 mm.
    // The second sweep, along X, leaves it at 1 mm throughout.
    let src = LID
        .replace(
            "link(a,b)",
            "link(a,b,slide_z(-0.75mm,0mm,0mm),slide_x(0mm,1mm,0mm))",
        )
        .replace(
            "emit assembly",
            "obligation(always(clearance(lid,base)+1mm >= 1.5mm),fdm); emit assembly",
        );
    let dir = tempfile::tempdir().expect("directory");
    let (rc, text) = run(dir.path(), &src, &["verify", "--json"]);
    assert_eq!(rc, 1, "{text}");
    assumed(&text, "\"check\":\"obligation\"");
    assert!(text.contains("\"at\":-0.75"), "{text}");
}

#[test]
fn plain_deferred_requirement_keeps_the_old_summary() {
    let dir = tempfile::tempdir().expect("directory");
    let src = "fn main(){process fdm; let b=box(10mm,10mm,10mm); obligation(volume(b)<=900mm*1mm*1mm,fdm); emit b;}";
    for action in ["check", "build"] {
        let (rc, text) = run(dir.path(), src, &[action]);
        assert_eq!(rc, 0, "{text}");
        assert!(
            text.contains("deferred to post-build") && !text.contains("NOT CHECKED:"),
            "{text}"
        );
        let (rc, text) = run(dir.path(), src, &[action, "--json", "--proven"]);
        assert_eq!(rc, 3, "{text}");
        assert!(text.contains("\"not_checked\":1"), "{text}");
    }
}
