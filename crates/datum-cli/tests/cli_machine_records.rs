//! What `datum assembly --json` hands out of a machine: how it can move, its joints, motions and
//! poses, and what holds its parts; the exit code of its requirements. Requires the default `occt`
//! feature.

use std::path::Path;
use std::process::Command;

use serde_json::Value;

struct Run {
    exit: i32,
    stdout: String,
    stderr: String,
}

/// Runs datum in `dir`, with the store of old reports in `store`.
fn datum(dir: &Path, args: &[&str], store: Option<&Path>) -> Run {
    let store = store.map_or("off".into(), |s| s.as_os_str().to_owned());
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", store)
        .output()
        .expect("run datum");
    Run {
        exit: out.status.code().expect("an exit code"),
        stdout: String::from_utf8(out.stdout).expect("UTF-8"),
        stderr: String::from_utf8(out.stderr).expect("UTF-8"),
    }
}

fn design(source: &str) -> tempfile::TempDir {
    let dir = tempfile::tempdir().expect("a directory");
    std::fs::write(dir.path().join("d.datum"), source).expect("write the design");
    dir
}

#[test]
fn std_links_in_all_build_commands_and_errors() {
    let pin = include_str!("fixtures/links/pin.datum");
    let dir = design(pin);
    for args in [
        &["check", "d.datum"][..],
        &["build", "d.datum", "-o", "pin.step"],
        &["assembly", "d.datum", "--json"],
        &["export", "d.datum", "-o", "parts"],
    ] {
        let run = datum(dir.path(), args, None);
        assert_eq!(run.exit, 0, "{args:?} {} {}", run.stdout, run.stderr);
        if args[0] == "assembly" {
            let all = records(&run);
            let joint = of_kind(&all, "joint")[0];
            assert_eq!(joint["form"], "pivot");
            assert_eq!(joint["range"], serde_json::json!([-30.0, 30.0]));
        }
    }
    assert!(dir.path().join("pin.step").is_file());
    assert!(dir.path().join("parts/hub.stl").is_file());
    let bad = design(&pin.replace("-30deg, 30deg", "30deg, -30deg"));
    let run = datum(bad.path(), &["check", "d.datum"], None);
    assert_eq!(run.exit, 1);
    assert!(run.stderr.contains("[E0773]"), "{}", run.stderr);
    assert!(run.stderr.contains("std/links.datum:3:"), "{}", run.stderr);
}

fn records(run: &Run) -> Vec<Value> {
    (run.stdout.lines())
        .map(|l| serde_json::from_str(l).unwrap_or_else(|e| panic!("{e}: {l}")))
        .collect()
}

fn assembly(source: &str, more: &[&str]) -> Vec<Value> {
    let dir = design(source);
    let args = [&["assembly", "d.datum", "--json"], more].concat();
    records(&datum(dir.path(), &args, None))
}

fn of_kind<'a>(all: &'a [Value], kind: &str) -> Vec<&'a Value> {
    all.iter().filter(|r| r["kind"] == kind).collect()
}

fn number(v: &Value) -> f64 {
    v.as_f64().unwrap_or_else(|| panic!("no number: {v}"))
}

/// `shift_mm` and the turn about +Z of `body` in a pose of a flat machine.
fn flat(pose: &Value, body: &str) -> ([f64; 2], f64) {
    let all = pose["bodies"].as_array().expect("bodies");
    let b = (all.iter().find(|b| b["body"] == body)).unwrap_or_else(|| panic!("{body}: {pose}"));
    let [x, y, z] = [0, 1, 2].map(|k| number(&b["shift_mm"][k]));
    assert!(z.abs() < NEAR, "{b}");
    assert_eq!(b["turn_axis"], serde_json::json!([0.0, 0.0, 1.0]), "{b}");
    ([x, y], number(&b["turn_deg"]))
}

fn joint_value(pose: &Value, joint: &str) -> f64 {
    let all = pose["joints"].as_array().expect("joints");
    let j = all.iter().find(|j| j["joint"] == joint);
    number(&j.unwrap_or_else(|| panic!("{joint}: {pose}"))["value"])
}

const NEAR: f64 = 1e-6;

/// Whether a body stands as one that was turned by `turn` degrees about where `home` was, which is
/// now at `to`.
fn stands((shift, turn): ([f64; 2], f64), home: [f64; 2], to: [f64; 2], by: f64) -> bool {
    let (s, c) = by.to_radians().sin_cos();
    let want = [
        to[0] - (c * home[0] - s * home[1]),
        to[1] - (s * home[0] + c * home[1]),
    ];
    let off = (turn - by).rem_euclid(360.0);
    (shift[0] - want[0]).abs() < NEAR
        && (shift[1] - want[1]).abs() < NEAR
        && off.min(360.0 - off) < NEAR
}

const PINS: &str = "struct Pin { d: Length }
fn pin(d: Length, x: Length, y: Length) -> Solid { return move(cylinder(d, 2mm, datum_z()), x, y, 0mm); }
fn bar(x: Length, y: Length, len: Length, by: Angle, z: Length) -> Solid {
    return move(rotate(move(box(len, 4mm, 2mm), 0mm, -2mm, 0mm), 0, 0, 1, by), x, y, z);
}
// A guide on the line through (x, y) with the direction (u, v).
fn way(d: Length, x: Length, y: Length, u: Dimensionless, v: Dimensionless) -> Solid {
    return move(rotate(cylinder(d, 5mm, datum_z()), 0 - v, u, 0, 90deg), x, y, 0mm);
}
";

/// Where the end of the coupler of a four-bar is, on its left: crank 20, coupler 50 and follower 40
/// mm long, the ground pivots at (0, 0) and (60, 0).
fn four_bar(crank: f64) -> ([f64; 2], [f64; 2]) {
    let (s, c) = crank.to_radians().sin_cos();
    let a = [20.0 * c, 20.0 * s];
    let d = [60.0 - a[0], -a[1]];
    let l = d[0].hypot(d[1]);
    let along = (50.0 * 50.0 - 40.0 * 40.0 + l * l) / (2.0 * l);
    let up = (50.0 * 50.0 - along * along).sqrt();
    let b = [
        a[0] + (along * d[0] - up * d[1]) / l,
        a[1] + (along * d[1] + up * d[0]) / l,
    ];
    (a, b)
}

fn direction(from: [f64; 2], to: [f64; 2]) -> f64 {
    (to[1] - from[1]).atan2(to[0] - from[0]).to_degrees()
}

// Value: protects=the poses of a linkage with a loop are the ones its drawing has, over more than a
// half turn of the drive, and every joint value is told with them; fails_when=the transform is told
// the other way round, about another point, or a turn past 180 deg loses a whole turn; why_new=no
// test held a pose against another solution; seam=none; no_claim=what the kernel measures.
#[test]
fn a_four_bar_stands_where_its_circles_meet() {
    let (built, lo, hi) = (90.0, -100.0, 200.0);
    let (a0, b0) = four_bar(built);
    let (coupler0, follower0) = (direction(a0, b0), direction([60.0, 0.0], b0));
    let source = format!(
        "{PINS}
fn m() -> Part {{
    let ground = bar(0mm, 0mm, 60mm, 0deg, -20mm);
    let crank = bar(0mm, 0mm, 20mm, {built}deg, 0mm);
    let coupler = bar({}mm, {}mm, 50mm, {coupler0}deg, 10mm);
    let follower = bar(60mm, 0mm, 40mm, {follower0}deg, 20mm);
    pivot(provide(ground.a, Pin {{ d: 3mm }}, pin(3mm, 0mm, 0mm)), provide(crank.a, Pin {{ d: 3.2mm }}, pin(3.2mm, 0mm, 0mm)), {lo}deg, {hi}deg);
    pivot(provide(crank.b, Pin {{ d: 3mm }}, pin(3mm, {}mm, {}mm)), provide(coupler.a, Pin {{ d: 3.2mm }}, pin(3.2mm, {}mm, {}mm)));
    pivot(provide(coupler.b, Pin {{ d: 3mm }}, pin(3mm, {}mm, {}mm)), provide(follower.b, Pin {{ d: 3.2mm }}, pin(3.2mm, {}mm, {}mm)));
    pivot(provide(ground.b, Pin {{ d: 3mm }}, pin(3mm, 60mm, 0mm)), provide(follower.a, Pin {{ d: 3.2mm }}, pin(3.2mm, 60mm, 0mm)));
    return assembly(ground, crank, coupler, follower);
}}
fn main() {{ process fdm; emit m(); }}",
        a0[0], a0[1], a0[0], a0[1], a0[0], a0[1], b0[0], b0[1], b0[0], b0[1]
    );
    // (Two steps are 300 deg apart: a turn is still counted on.)
    for steps in [2, 11] {
        let all = assembly(&source, &["--poses", &steps.to_string()]);
        let poses = of_kind(&all, "pose");
        assert_eq!(poses.len(), steps);
        for (i, pose) in poses.iter().enumerate() {
            let q = lo + (hi - lo) * i as f64 / (steps - 1) as f64;
            assert_eq!(pose["status"], "pass", "{pose}");
            assert_eq!(
                (&pose["drive"], &pose["unit"]),
                (&"pivot #0".into(), &"deg".into())
            );
            assert_eq!(
                (
                    number(&pose["step"]) as usize,
                    number(&pose["steps"]) as usize
                ),
                (i + 1, steps)
            );
            assert!((number(&pose["drive_value"]) - q).abs() < NEAR, "{pose}");
            let (a, b) = four_bar(built + q);
            assert_eq!(flat(pose, "ground"), ([0.0, 0.0], 0.0));
            assert!(
                stands(flat(pose, "crank"), [0.0, 0.0], [0.0, 0.0], q),
                "{pose}"
            );
            let coupler = direction(a, b) - coupler0;
            assert!(stands(flat(pose, "coupler"), a0, a, coupler), "{pose}");
            let follower = direction([60.0, 0.0], b) - follower0;
            assert!(
                stands(flat(pose, "follower"), [60.0, 0.0], [60.0, 0.0], follower),
                "{pose}"
            );
            assert!((joint_value(pose, "pivot #0") - q).abs() < NEAR, "{pose}");
            // (What the coupler turns on the crank: a whole turn back or on is another value.)
            let turned = coupler - 360.0 * (coupler / 360.0).round() - q;
            assert!(
                (joint_value(pose, "pivot #1") - turned).abs() < NEAR,
                "{turned}: {pose}"
            );
        }
        // And what each joint passes through.
        let motion = of_kind(&all, "motion")[0];
        let drive = &motion["joints"][0];
        assert_eq!(drive["joint"], "pivot #0");
        assert_eq!(
            (number(&drive["lowest"]), number(&drive["highest"])),
            (lo, hi)
        );
        assert_eq!(
            motion["joints"].as_array().map(Vec::len),
            Some(4),
            "{motion}"
        );
    }
}

// Value: protects=where the loops do not close the pose is told as one that was not found, with a
// reason and without places, and no pair passes for the part of the travel nobody saw;
// fails_when=such a step is left out, or a pair whose boxes stay apart at the samples that have a
// pose reads as clear; why_new=as above; seam=none.
#[test]
fn a_pose_that_is_not_found_is_told() {
    // Crank 40, coupler 30 and follower 20 on a ground of 60: they reach up to 55.8 deg.
    let (s, c) = 45_f64.to_radians().sin_cos();
    let a = [40.0 * c, 40.0 * s];
    let d = [60.0 - a[0], -a[1]];
    let l = d[0].hypot(d[1]);
    let along = (900.0 - 400.0 + l * l) / (2.0 * l);
    let up = (900.0 - along * along).sqrt();
    let b = [
        a[0] + (along * d[0] - up * d[1]) / l,
        a[1] + (along * d[1] + up * d[0]) / l,
    ];
    let hinge = |one: &str, other: &str, [x, y]: [f64; 2], range: &str| {
        format!("pivot(provide({one}, Pin {{ d: 3mm }}, pin(3mm, {x}mm, {y}mm)), provide({other}, Pin {{ d: 3.2mm }}, pin(3.2mm, {x}mm, {y}mm)){range});")
    };
    let source = format!(
        "{PINS}
fn m() -> Part {{
    let ground = bar(0mm, 0mm, 60mm, 0deg, -20mm);
    let crank = bar(0mm, 0mm, 40mm, 45deg, 0mm);
    let coupler = bar({}mm, {}mm, 30mm, {}deg, 10mm);
    let follower = bar(60mm, 0mm, 20mm, {}deg, 20mm);
    {}
    {}
    {}
    {}
    return assembly(ground, crank, coupler, follower);
}}
fn main() {{ process fdm; emit m(); }}",
        a[0],
        a[1],
        direction(a, b),
        direction([60.0, 0.0], b),
        hinge("ground.a", "crank.a", [0.0, 0.0], ", -10deg, 30deg"),
        hinge("crank.b", "coupler.a", a, ""),
        hinge("coupler.b", "follower.b", b, ""),
        hinge("ground.b", "follower.a", [60.0, 0.0], "")
    );
    let all = assembly(&source, &["--poses", "5"]);
    let poses = of_kind(&all, "pose");
    let found: Vec<&Value> = poses.iter().map(|p| &p["status"]).collect();
    assert_eq!(found, ["pass", "pass", "pass", "fail", "fail"]);
    for p in &poses[3..] {
        assert!(
            p["reason"].as_str().is_some_and(|r| r.contains("close")),
            "{p}"
        );
        assert_eq!(p["bodies"], serde_json::json!([]), "{p}");
    }
    let motion = of_kind(&all, "motion")[0];
    assert_eq!(motion["status"], "fail", "{motion}");
    let open = motion["not_closed_at_drive"].as_array().expect("values");
    // (The travel is counted from where the crank is drawn.)
    assert!(open.iter().all(|q| number(q) > 10.7), "{open:?}");
    let pairs = motion["pairs"].as_array().expect("pairs");
    assert!(
        !pairs.is_empty() && pairs.iter().all(|p| p["status"] != "pass"),
        "{motion}"
    );
}

// Value: protects=the poses of a crank on crossed slides and of a wedge that opens two jaws are the
// drawing's; fails_when=a rail's shift is told in the frame of the part it runs on, or one jaw goes
// the way of the other; why_new=as above; seam=none; no_claim=what the kernel measures.
#[test]
fn slides_and_wedges_stand_where_their_drawing_puts_them() {
    let start = 120.0_f64;
    let on_circle = |by: f64| {
        let (s, c) = by.to_radians().sin_cos();
        [30.0 * c, 30.0 * s]
    };
    let p0 = on_circle(start);
    let (px, py) = (p0[0], p0[1]);
    let carrier = format!(
        "{PINS}
fn m() -> Part {{
    let ground = bar(0mm, 0mm, 60mm, 0deg, -20mm);
    let crank = bar(0mm, 0mm, 30mm, {start}deg, 0mm);
    let carriage = move(box(10mm, 10mm, 2mm), 60mm, 60mm, 0mm);
    let platform = move(box(10mm, 10mm, 2mm), {px}mm, {py}mm, 10mm);
    pivot(provide(ground.a, Pin {{ d: 3mm }}, pin(3mm, 0mm, 0mm)), provide(crank.a, Pin {{ d: 3.2mm }}, pin(3.2mm, 0mm, 0mm)), -90deg, 0deg, 0deg);
    pivot(provide(crank.b, Pin {{ d: 3mm }}, pin(3mm, {px}mm, {py}mm)), provide(platform.a, Pin {{ d: 3.2mm }}, pin(3.2mm, {px}mm, {py}mm)));
    rail(provide(ground.x, Pin {{ d: 3mm }}, way(3mm, 0mm, 50mm, 1, 0)), provide(carriage.x, Pin {{ d: 3.2mm }}, way(3.2mm, 0mm, 50mm, 1, 0)), -60mm, 60mm);
    rail(provide(carriage.y, Pin {{ d: 3mm }}, way(3mm, 50mm, 0mm, 0, 1)), provide(platform.y, Pin {{ d: 3.2mm }}, way(3.2mm, 50mm, 0mm, 0, 1)), -60mm, 60mm);
    return assembly(ground, crank, carriage, platform);
}}
fn main() {{ process fdm; emit m(); }}"
    );
    let all = assembly(&carrier, &["--poses", "7"]);
    let poses = of_kind(&all, "pose");
    assert_eq!(poses.len(), 7);
    for (i, pose) in poses.iter().enumerate() {
        let q = -90.0 + 15.0 * i as f64;
        let p = on_circle(start + q);
        let (x, y) = (p[0] - p0[0], p[1] - p0[1]);
        assert!(
            stands(flat(pose, "crank"), [0.0, 0.0], [0.0, 0.0], q),
            "{pose}"
        );
        assert!(
            stands(flat(pose, "carriage"), [0.0, 0.0], [x, 0.0], 0.0),
            "{pose}"
        );
        assert!(
            stands(flat(pose, "platform"), [0.0, 0.0], [x, y], 0.0),
            "{pose}"
        );
        assert!((joint_value(pose, "rail #2") - x).abs() < NEAR, "{pose}");
        assert!((joint_value(pose, "rail #3") - y).abs() < NEAR, "{pose}");
    }

    // The crank points up a third of its way: no halving of the travel meets that, a step does.
    let top = 30.0 * (1.0 - start.to_radians().sin());
    let short = carrier.replace(
        "way(3.2mm, 50mm, 0mm, 0, 1)), -60mm, 60mm)",
        &format!("way(3.2mm, 50mm, 0mm, 0, 1)), -60mm, {}mm)", top - 2e-5),
    );
    let all = assembly(&short, &["--poses", "4"]);
    let poses = of_kind(&all, "pose");
    let found: Vec<&Value> = poses.iter().map(|p| &p["status"]).collect();
    assert_eq!(found, ["pass", "pass", "fail", "pass"], "{poses:?}");
    let motion = of_kind(&all, "motion")[0];
    assert_eq!(motion["status"], "fail", "{motion}");
    let left = &motion["out_of_range"][0];
    assert_eq!(left["joint"], "rail #3", "{motion}");
    assert!((number(&left["at_drive"]) + 30.0).abs() < 1e-9, "{motion}");
    assert!((number(&left["value"]) - top).abs() < NEAR, "{motion}");
    // What a step shows of the travel is part of it.
    let joints = motion["joints"].as_array().expect("joints");
    let of = joints.iter().find(|j| j["joint"] == "rail #3");
    let highest = number(&of.expect("rail #3")["highest"]);
    assert!((highest - top).abs() < NEAR, "{motion}");

    // The driver goes up, and its slots at 3 : 4 push the jaws out.
    let slot = |jaw: &str, x: i32, u: &str| {
        format!(
            "rail(provide(driver.{jaw}, Pin {{ d: 3mm }}, way(3mm, {x}mm, 0mm, {u}, 0.8)), provide({jaw}.slot, Pin {{ d: 3.2mm }}, way(3.2mm, {x}mm, 0mm, {u}, 0.8)), -50mm, 50mm);
    rail(provide(ground.{jaw}, Pin {{ d: 3mm }}, way(3mm, {x}mm, 30mm, 1, 0)), provide({jaw}.way, Pin {{ d: 3.2mm }}, way(3.2mm, {x}mm, 30mm, 1, 0)), -50mm, 50mm);"
        )
    };
    let gripper = format!(
        "{PINS}
fn m() -> Part {{
    let ground = bar(0mm, 0mm, 60mm, 0deg, -20mm);
    let driver = bar(0mm, 0mm, 20mm, 0deg, 0mm);
    let left = bar(-20mm, 30mm, 10mm, 0deg, 10mm);
    let right = bar(20mm, 30mm, 10mm, 0deg, 10mm);
    rail(provide(ground.y, Pin {{ d: 3mm }}, way(3mm, 0mm, 0mm, 0, 1)), provide(driver.y, Pin {{ d: 3.2mm }}, way(3.2mm, 0mm, 0mm, 0, 1)), 0mm, 20mm, 0mm);
    {}
    {}
    return assembly(ground, driver, left, right);
}}
fn main() {{ process fdm; emit m(); }}",
        slot("left", -20, "0.6"),
        slot("right", 20, "-0.6"),
    );
    let all = assembly(&gripper, &["--poses", "5"]);
    let poses = of_kind(&all, "pose");
    assert_eq!(poses.len(), 5);
    for (i, pose) in poses.iter().enumerate() {
        let q = 5.0 * i as f64;
        assert_eq!(pose["drive"], "rail #0");
        assert!(
            stands(flat(pose, "driver"), [0.0, 0.0], [0.0, q], 0.0),
            "{pose}"
        );
        // The slot of the left jaw leans to the right: what goes up under it pushes it left.
        let out = 0.75 * q;
        assert!(
            stands(flat(pose, "left"), [0.0, 0.0], [-out, 0.0], 0.0),
            "{pose}"
        );
        assert!(
            stands(flat(pose, "right"), [0.0, 0.0], [out, 0.0], 0.0),
            "{pose}"
        );
    }
}

/// A lid that is glued on a box beside a lever on a pin with a head; the lever can turn into a post.
const LEVER: &str = "struct Pin { d: Length }
fn pin(d: Length, z: Length, h: Length) -> Solid { return move(cylinder(d, h, datum_z()), 0mm, 0mm, z); }
fn m() -> Part {
    let base = fuse(move(box(60mm, 30mm, 5mm), -15mm, -15mm, 0mm), pin(4mm, 0mm, 11mm), POST);
    let lever = cut(move(box(30mm, 8mm, 5mm), -4mm, -4mm, 5.5mm), pin(4.6mm, 0mm, 20mm));
    let head = pin(9mm, 11mm, 2mm);
    pivot(provide(base.axle, Pin { d: 4mm }, pin(4mm, 5mm, 6mm)), provide(lever.bore, Pin { d: 4.6mm }, pin(4.6mm, 5mm, 6mm)), 0deg, 60deg);
    glue(provide(base.top, Pin { d: 4mm }, pin(4mm, 11mm, 1mm)), provide(head.under, Pin { d: 4mm }, pin(4mm, 11mm, 1mm)));
    obligation(clearance(lever, base) >= LEASTmm, fdm);
    MORE
    return assembly(base, lever, head);
}
fn main() { process fdm; emit m(); }
";

fn lever(post: &str, least: &str, more: &str) -> String {
    let source = LEVER.replace("POST", post).replace("LEAST", least);
    source.replace("MORE", more)
}

const FAR: &str = "move(box(3mm, 3mm, 20mm), 40mm, -14mm, 0mm)";
const NEARBY: &str = "move(box(3mm, 3mm, 20mm), 12mm, 11mm, 0mm)";

// Value: protects=every field of every record: the names, the units, the numbers and what is null
// where there is nothing; fails_when=a field is renamed, dropped or counted in another unit without a
// look at docs/CLI.md, which lists them; why_new=nothing pinned them; seam=none.
#[test]
fn the_records_of_a_machine_are_the_stored_ones() {
    let dir = design(&lever(FAR, "0.1", ""));
    let args = [
        "assembly", "d.datum", "--json", "--poses", "2", "--bodies", "out",
    ];
    let run = datum(dir.path(), &args, None);
    assert_eq!(run.exit, 0, "{}\n{}", run.stdout, run.stderr);
    let kinds = [
        "freedom",
        "joint",
        "retention",
        "motion",
        "pose",
        "body",
        "result",
    ];
    let mut told = String::new();
    for mut r in records(&run) {
        // What only the fineness of the triangles decides.
        for of in ["volume_mm3", "triangles"] {
            if r[of].is_number() {
                r[of] = "a number".into();
            }
        }
        for pair in r["pairs"].as_array_mut().into_iter().flatten() {
            let (gap, least) = (
                number(&pair["smallest_gap_mm"]),
                number(&pair["gap_at_least_mm"]),
            );
            // (Between two samples no part moves farther than 0.25 mm.)
            assert!(least <= gap && gap < least + 0.25, "{pair}");
            pair["gap_at_least_mm"] = "a number".into();
        }
        if kinds.iter().any(|k| r["kind"] == *k) {
            told += &format!("{r:#}\n");
        }
    }
    insta::assert_snapshot!("records_of_a_lever", told);
}

// Value: protects=the record of a requirement says how near its parts come on the way, with the
// fields docs/CLI.md lists, and of a pair that collides that and no gap; fails_when=a field is renamed or
// dropped, or the number is that of the machine as built; why_new=it had the verdict alone;
// seam=report::requirement; no_claim=none
#[test]
fn a_requirement_says_how_near_its_parts_come_on_the_way() {
    let on_the_way = |post: &str| {
        let all = assembly(&lever(post, "0.1", ""), &[]);
        let found = (all.iter()).find(|r| r["check"] == "obligation");
        let found = found.unwrap_or_else(|| panic!("{all:?}"));
        let motion = of_kind(&all, "motion")[0].clone();
        (found["on_the_way"].clone(), motion)
    };
    // The bore is 0.3 mm wider than the pin all round, at every angle.
    let (mut way, _) = on_the_way(FAR);
    let least = number(&way[0]["gap_at_least_mm"]);
    assert!((0.0..0.3).contains(&least), "{way}");
    way[0]["gap_at_least_mm"] = "a number".into();
    let expected = serde_json::json!([{
        "assembly_number": 1,
        "drive": "pivot #0",
        "unit": "deg",
        "from": 0.0,
        "to": 60.0,
        "moving_pairs": 1,
        "colliding_pairs": 0,
        "unmeasured_pairs": 0,
        "a": "base",
        "b": "lever",
        "collides_at_drive": null,
        "smallest_gap_mm": 0.3,
        "smallest_gap_at_drive": 0.0,
        "gap_at_least_mm": "a number",
        "measured_as": [],
    }]);
    assert_eq!(way, expected);

    let (way, motion) = on_the_way(NEARBY);
    let pairs = motion["pairs"].as_array().expect("pairs");
    let hit = pairs.iter().find(|p| p["status"] == "fail").expect("a hit");
    let way = &way[0];
    assert_eq!((&way["a"], &way["b"]), (&hit["a"], &hit["b"]), "{way}");
    assert_eq!(way["collides_at_drive"], hit["collides_at_drive"], "{way}");
    assert_eq!(way["colliding_pairs"], 1, "{way}");
    for none in [
        "smallest_gap_mm",
        "smallest_gap_at_drive",
        "gap_at_least_mm",
    ] {
        assert!(way[none].is_null(), "{none}: {way}");
    }
}

// Value: protects=another program can read the whole stream; fails_when=a line is no JSON (a NaN, a
// line of plain text); why_new=the records are for programs that are not ours; seam=none.
#[test]
fn python_reads_the_whole_stream() {
    let dir = design(&lever(FAR, "0.1", ""));
    let args = ["assembly", "d.datum", "--json", "--poses", "3"];
    let run = datum(dir.path(), &args, None);
    std::fs::write(dir.path().join("said"), &run.stdout).expect("write");
    let program = "import json, sys
def strict(x): raise ValueError(x)
all = [json.loads(line, parse_constant=strict) for line in open('said', encoding='utf-8')]
print(sorted({r['kind'] for r in all}), sum(len(r['bodies']) for r in all if r['kind'] == 'pose'))";
    let python = Command::new("python3")
        .args(["-I", "-c", program])
        .current_dir(dir.path())
        .output()
        .expect("python3");
    let said = String::from_utf8_lossy(&python.stdout).into_owned();
    let failed = String::from_utf8_lossy(&python.stderr);
    assert!(python.status.success(), "{failed}");
    for kind in [
        "body",
        "check",
        "freedom",
        "joint",
        "motion",
        "pose",
        "result",
        "retention",
    ] {
        assert!(said.contains(&format!("'{kind}'")), "{kind}: {said}");
    }
    assert!(said.trim_end().ends_with("] 6"), "{said}");
}

// Value: protects=what is found on the way is told with its reason: a pair that collides, and a part
// that comes off its pin with the way it goes; fails_when=a failed motion or claim is told as a
// status alone, or a pair that collides has a gap; why_new=as above; seam=none.
#[test]
fn what_fails_is_told_with_its_reason() {
    let all = assembly(&lever(NEARBY, "0.1", ""), &["--poses", "2"]);
    let motion = of_kind(&all, "motion")[0];
    assert_eq!(motion["status"], "fail", "{motion}");
    let pairs = motion["pairs"].as_array().expect("pairs");
    let hit = (pairs.iter()).find(|p| p["status"] == "fail");
    let hit = hit.unwrap_or_else(|| panic!("{motion}"));
    assert_eq!((&hit["a"], &hit["b"]), (&"base".into(), &"lever".into()));
    let reason = hit["reason"].as_str().expect("a reason");
    assert!(
        motion["reason"]
            .as_str()
            .is_some_and(|r| r.contains(reason)),
        "{motion}"
    );
    // (The lever's edge is 4 mm off its middle line; it meets the post's far lower corner first.)
    let at = number(&hit["collides_at_drive"]);
    let touches = 11_f64.atan2(15.0).to_degrees() - (4.0 / 15_f64.hypot(11.0)).asin().to_degrees();
    assert!(
        (touches..touches + 1.0).contains(&at),
        "{at}, not from {touches} on"
    );
    assert!(
        hit["smallest_gap_mm"].is_null() && hit["smallest_gap_at_drive"].is_null(),
        "{hit}"
    );
    assert_eq!(hit["clearance_required"], true, "{hit}");
    // The poses are told all the same.
    assert_eq!(of_kind(&all, "pose").len(), 2);

    // Without the head the lever comes off.
    let loose = lever(FAR, "0.1", "").replace("pin(9mm, 11mm, 2mm)", "pin(4mm, 11mm, 2mm)");
    let all = assembly(&loose, &[]);
    let claims = of_kind(&all, "retention");
    let [up, down] = ["fail", "pass"].map(|s| {
        let r = claims.iter().find(|r| r["status"] == s);
        *r.unwrap_or_else(|| panic!("{s}: {claims:?}"))
    });
    assert_eq!(
        (&up["part"], &up["way_out"]),
        (&"lever".into(), &"slide-off".into())
    );
    assert_eq!(up["direction"], serde_json::json!([0.0, 0.0, 1.0]));
    // (Off when its underside, at 5.5, is past the head's top, at 13.)
    assert!(number(&up["off_after_mm"]) >= 7.5 - 1e-6, "{up}");
    assert!(up["held_by"].is_null() && up["reason"].is_string(), "{up}");
    assert_eq!(down["held_by"], "base", "{down}");
    // Down it is 0.5 mm to the base.
    let within = number(&down["in_the_way"][0]["met_within_mm"]);
    assert!((0.5..1.1).contains(&within), "{down}");
    let freedom = of_kind(&all, "freedom")[0];
    assert_eq!(freedom["not_held"][0]["part"], "lever", "{freedom}");
}

// Value: protects=where a part gets past its stop is told as a number: the angle at which a lever comes
// out from under a tab, and that a disc is moved aside past a tab that reaches over it by less than its
// play; fails_when=a program has to read it out of the sentence, or the angle is one at which the tab
// is still in the way; seam=none.
#[test]
fn where_a_part_gets_past_its_stop_is_told() {
    // The way up of what is under a `tab` that stands on a `post` beside it, in place of the head.
    let bar = "move(box(30mm, 8mm, 5mm), -4mm, -4mm, 5.5mm)";
    let up = |post: &str, tab: &str, arm: &str| {
        let source = lever(post, "0.1", "").replace("pin(9mm, 11mm, 2mm)", tab);
        let all = assembly(&source.replace(bar, arm), &[]);
        let claims = of_kind(&all, "retention");
        let up = (claims.iter()).find(|r| r["direction"] == serde_json::json!([0.0, 0.0, 1.0]));
        (*up.unwrap_or_else(|| panic!("{claims:?}"))).clone()
    };
    // The tab covers the arm (4 mm to either side of its middle line) up to 2 mm from that line,
    // from 15 mm off the pin on.
    let post = "move(box(10mm, 6mm, 11mm), 15mm, -14mm, 0mm)";
    let turned = up(post, "move(box(10mm, 12mm, 2mm), 15mm, -14mm, 11mm)", bar);
    assert_eq!(turned["status"], "fail", "{turned}");
    let by = number(&turned["passes_turned_deg"]);
    let free = (4.0 / 15_f64.hypot(2.0)).asin().to_degrees() - 2_f64.atan2(15.0).to_degrees();
    // (Moved aside by its play, 0.3 mm, it needs a little less.)
    assert!(
        (free - 2.0..=60.0).contains(&by),
        "{by}, free from {free} on"
    );
    assert_eq!(turned["passes_aside"], false, "{turned}");
    // (The pin ends 5.5 mm above the lever's underside.)
    assert!(
        (number(&turned["off_after_mm"]) - 5.5).abs() < 0.1,
        "{turned}"
    );
    assert_eq!(turned["in_the_way"][0]["part"], "head", "{turned}");
    let says = turned["reason"].as_str().expect("a reason");
    assert!(says.contains(&format!("turned by {by:.1}deg")), "{says}");

    // It reaches 0.2 mm over the rim of a disc.
    let post = "move(box(5mm, 6mm, 11mm), 11mm, -3mm, 0mm)";
    let tab = "move(box(6.2mm, 6mm, 2mm), 9.8mm, -3mm, 11mm)";
    let aside = up(post, tab, "pin(20mm, 5.5mm, 5mm)");
    assert_eq!(aside["status"], "indeterminate", "{aside}");
    assert_eq!(aside["passes_aside"], true, "{aside}");
    assert!(aside["passes_turned_deg"].is_null(), "{aside}");
    assert!(aside["off_after_mm"].is_null(), "{aside}");
}

// Value: protects=one call of `datum assembly` answers for the requirements too: 1 when one fails, 3
// when one is not measured, 0 when all pass, the same from the store, and with `--brief` every one of
// them; fails_when=a design whose requirement fails or was never measured ends with 0; why_new=the
// command said nothing about them; seam=none.
#[test]
fn a_requirement_decides_the_exit_code() {
    let store = tempfile::tempdir().expect("a directory");
    for (least, exit, status) in [("0.1", 0, "PASS"), ("5", 1, "FAIL")] {
        let dir = design(&lever(FAR, least, ""));
        for more in [&[][..], &["--brief"], &["--brief"]] {
            let args = [&["assembly", "d.datum"], more].concat();
            let run = datum(dir.path(), &args, Some(store.path()));
            let said = format!("{}{}", run.stdout, run.stderr);
            assert_eq!(run.exit, exit, "{more:?}: {said}");
            let line = format!("{status}: clearance(lever, base) >= {least}mm");
            assert!(said.contains(&line), "{more:?}: {said}");
        }
        let verify = datum(dir.path(), &["verify", "d.datum"], None);
        assert_eq!(verify.exit, exit, "{}", verify.stderr);
    }
    // Nothing runs the simulation unasked, and the last line says how it is asked for.
    let fem = "lever.material = petg;
    let bent = load_case(lever, [fixture(move(box(1mm, 30mm, 20mm), -5mm, -15mm, 0mm))], [force(move(box(2mm, 30mm, 20mm), 25mm, -15mm, 0mm), (0N, 0N, -1N))]);
    obligation(safety_factor(lever, bent) >= 1.2, fdm);";
    let dir = design(&lever(FAR, "0.1", fem));
    let run = datum(dir.path(), &["assembly", "d.datum", "--brief"], None);
    let said = format!("{}{}", run.stdout, run.stderr);
    assert_eq!(run.exit, 3, "{said}");
    assert!(
        run.stderr.contains("not run (datum simulate or --fem)"),
        "{said}"
    );
}

// Value: protects=a stored report answers for the poses that were asked for; fails_when=`--poses 5`
// is answered with the 2 stored before it, or without any; why_new=the option is new; seam=none.
#[test]
fn the_store_tells_the_poses_apart() {
    let store = tempfile::tempdir().expect("a directory");
    let dir = design(&lever(FAR, "0.1", ""));
    let poses = |more: &[&str]| {
        let args = [&["assembly", "d.datum", "--json"], more].concat();
        let run = datum(dir.path(), &args, Some(store.path()));
        assert_eq!(run.exit, 0, "{}", run.stderr);
        (of_kind(&records(&run), "pose").len(), run.stdout)
    };
    let two = poses(&["--poses", "2"]);
    assert_eq!(two.0, 2);
    assert_eq!(poses(&["--poses", "5"]).0, 5);
    assert_eq!(poses(&[]).0, 0);
    assert_eq!(poses(&["--poses", "2"]), two);
}

// Value: protects=a request for poses that nothing can answer says why, and does not change the exit
// code; fails_when=the records are left out without a word; why_new=the option is new; seam=none.
#[test]
fn a_design_without_a_drive_says_that_it_has_no_poses() {
    let glued = "struct Pin { d: Length }
fn m() -> Part {
    let a = box(5mm, 5mm, 5mm);
    let b = box(5mm, 5mm, 5mm);
    let foot = cylinder(2mm, 1mm, datum_z());
    glue(provide(a.top, Pin { d: 2mm }, move(foot, 2mm, 2mm, 5mm)), provide(b.foot, Pin { d: 2mm }, move(foot, 2mm, 2mm, 0mm)));
    return assembly(a, b);
}
fn main() { process fdm; emit m(); }";
    let all = assembly(glued, &["--poses", "3"]);
    let poses = of_kind(&all, "pose");
    assert_eq!(poses.len(), 1, "{poses:?}");
    assert_eq!(poses[0]["status"], "indeterminate");
    assert_eq!(poses[0]["reason"], "no joint drives it");
    let freedom = of_kind(&all, "freedom")[0];
    assert_eq!(freedom["degrees_of_freedom"], 0);
    let bodies = of_kind(&all, "body");
    assert_eq!(bodies.len(), 1, "{bodies:?}");
    assert_eq!(bodies[0]["parts"], serde_json::json!(["a", "b"]));
    assert_eq!(all.last().unwrap()["exit"], 0);
}

// Value: protects=no pose passes and no file is written for a part that nothing places: it is told as
// such; fails_when=a loose part is written where it was drawn, as if it stood there; why_new=it was;
// seam=none.
#[test]
fn a_body_without_a_place_is_told() {
    let source = lever(FAR, "0.1", "let spare = box(3mm, 3mm, 3mm);").replace(
        "assembly(base, lever, head)",
        "assembly(base, lever, head, spare)",
    );
    let dir = design(&source);
    let args = [
        "assembly", "d.datum", "--json", "--poses", "2", "--bodies", "out",
    ];
    let run = datum(dir.path(), &args, None);
    assert_eq!(run.exit, 1, "{}", run.stderr);
    let all = records(&run);
    for pose in of_kind(&all, "pose") {
        assert_eq!(pose["status"], "indeterminate", "{pose}");
        let why = pose["reason"].as_str().expect("a reason");
        assert!(why.contains("nothing places `spare`"), "{why}");
        // The others are told.
        assert_eq!(flat(pose, "base"), ([0.0, 0.0], 0.0), "{pose}");
    }
    let bodies = of_kind(&all, "body");
    let spare = bodies.iter().find(|b| b["body"] == "spare").expect("spare");
    assert!(spare["stl"].is_null(), "{spare}");
    let why = spare["reason"].as_str().expect("a reason");
    assert!(why.contains("nothing places `spare`"), "{why}");
    assert!(!dir.path().join("out/spare.stl").exists());
    assert!(dir.path().join("out/lever.stl").exists());
}

// Value: protects=the records of two machines can be told apart, also when both are made by one
// function, printed anew and from the store; fails_when=a reader that joins a pose to a body finds
// two; why_new=the name of the function was all they carried; seam=none.
#[test]
fn records_say_which_emitted_assembly_they_are_of() {
    let source = lever(FAR, "0.1", "")
        .replace("fn m()", "fn m(len: Length)")
        .replace("box(30mm, 8mm, 5mm)", "box(len, 8mm, 5mm)")
        .replace("emit m();", "emit m(30mm); emit m(28mm);");
    let store = tempfile::tempdir().expect("a directory");
    let dir = design(&source);
    let mut before: Option<Vec<Value>> = None;
    for _ in 0..2 {
        let args = ["assembly", "d.datum", "--json", "--poses", "2"];
        let run = datum(dir.path(), &args, Some(store.path()));
        let all = records(&run);
        let mut seen = std::collections::BTreeMap::new();
        for r in &all {
            let named = match r["kind"].as_str().expect("a kind") {
                "body" => &r["body"],
                "joint" => &r["joint"],
                "motion" => &r["drive"],
                "pose" => &r["step"],
                "freedom" => &Value::Null,
                "retention" => {
                    assert!(r["assembly_number"].is_u64(), "{r}");
                    continue;
                }
                _ => continue,
            };
            let of = (r["kind"].to_string(), named.to_string());
            let number = r["assembly_number"].as_u64().expect("a number");
            assert_eq!(r["assembly"], "m", "{r}");
            seen.entry(of).or_insert_with(Vec::new).push(number);
        }
        assert!(seen.len() >= 7, "{seen:?}");
        // (The two machines have joints of their own.)
        for ((kind, name), numbers) in &seen {
            let own = kind.contains("joint") || kind.contains("motion");
            let want: &[u64] = match own {
                true if name.contains("#0") => &[1],
                true => &[2],
                false => &[1, 2],
            };
            assert_eq!(numbers, want, "{kind} {name}");
        }
        if let Some(before) = before.replace(all.clone()) {
            assert_eq!(before, all);
        }
    }
}

// Value: protects=what is free is told whether or not a drag has a handle for it: a part that is only
// set down slides two ways and spins; fails_when=a block on a plate reads as fixed; why_new=it did;
// seam=none; no_claim=whether it can be lifted off (retention).
#[test]
fn a_part_that_only_rests_is_free() {
    let source = "struct Pin { d: Length }
fn pin(d: Length) -> Solid { return cylinder(d, 6mm, datum_z()); }
fn m() -> Part {
    let plate = box(40mm, 40mm, 5mm);
    let block = box(10mm, 10mm, 10mm);
    let under = move(box(10mm, 10mm, 1mm), 10mm, 10mm, 5mm);
    rest(provide(plate.top, Pin { d: 1mm }, under), provide(block.under, Pin { d: 1mm }, box(10mm, 10mm, 1mm)));
    MORE
    return assembly(plate, blockLEVER);
}
fn main() { process fdm; emit m(); }";
    let alone = source.replace("MORE", "").replace("LEVER", "");
    let all = assembly(&alone, &[]);
    let freedom = of_kind(&all, "freedom")[0];
    assert_eq!(freedom["degrees_of_freedom"], 3, "{freedom}");
    assert_eq!(freedom["free_joints"], serde_json::json!(["rest #0"]));
    // On a slope as well it only slides along the edge between them; glued it stands still.
    let slope = "let side = move(rotate(box(10mm, 10mm, 1mm), 0, 1, 0, 40deg), 10mm, 10mm, 15mm);
    rest(provide(plate.fence, Pin { d: 1mm }, side), provide(block.side, Pin { d: 1mm }, move(side, -10mm, -10mm, -5mm)));";
    let glued = "glue(provide(plate.spot, Pin { d: 1mm }, move(pin(1mm), 12mm, 12mm, 5mm)), provide(block.spot, Pin { d: 1mm }, move(pin(1mm), 2mm, 2mm, 0mm)));";
    for (more, degrees) in [(slope, 1), (glued, 0)] {
        let held = source.replace("MORE", more).replace("LEVER", "");
        let all = assembly(&held, &[]);
        let freedom = of_kind(&all, "freedom")[0];
        assert_eq!(freedom["degrees_of_freedom"], degrees, "{freedom}");
        let free = freedom["free_joints"].as_array().map(Vec::is_empty);
        assert_eq!(free, Some(degrees == 0), "{freedom}");
    }
    // Beside a drive.
    let turned = "let lever = box(5mm, 5mm, 5mm);
    pivot(provide(plate.axle, Pin { d: 2mm }, move(pin(2mm), 35mm, 35mm, 5mm)), provide(lever.bore, Pin { d: 2.2mm }, pin(2.2mm)), 0deg, 5deg);";
    let both = source.replace("MORE", turned).replace("LEVER", ", lever");
    let all = assembly(&both, &[]);
    let freedom = of_kind(&all, "freedom")[0];
    assert_eq!(freedom["degrees_of_freedom"], 4, "{freedom}");
    assert_eq!(freedom["drives"], serde_json::json!(["pivot #1"]));
    assert_eq!(freedom["free_joints"], serde_json::json!(["rest #0"]));
}

// Value: protects=a joint counts as settled only where a spring or a stop decides where it is: a flap
// no spring acts on stays free, a plunger on its spring does not; fails_when=a machine whose flap
// swings freely reads as held; why_new=one answer was given for all joints; seam=none.
#[test]
fn a_joint_no_spring_acts_on_is_not_settled() {
    let flap = include_str!("../../../examples/compression_spring_travel.datum")
        .replace(
            "    let base = fuse(floor, pin, key);",
            "    let post = move(box(2mm, 2mm, 18mm), -11.5mm, -11.5mm, 4mm);\n    let base = fuse(floor, pin, key, post);",
        )
        .replace(
            "    return assembly(base, plunger, keeper);",
            r#"    let flap = move(box(2mm, 2mm, 18mm), -11.5mm, -11.5mm, 22mm);
    let hinge = move(cylinder(2mm, 1mm, datum_z()), -10.5mm, -10.5mm, 22mm);
    pivot(provide(base.hinge, Seat { d: 2mm }, hinge), provide(flap.hinge, Seat { d: 2.6mm }, hinge));
    return assembly(base, plunger, keeper, flap);"#,
        )
        .replace(
            "    let extended = plunger_fixture(32mm);\n    let pressed = plunger_fixture(28mm);\n    emit extended;\n    emit pressed;",
            "    emit plunger_fixture(32mm);",
        );
    let all = assembly(&flap, &[]);
    let freedom = of_kind(&all, "freedom")[0];
    assert_eq!(freedom["free_joints"], serde_json::json!(["pivot #1"]));
    let settled = &freedom["free_joints_settled_by_springs"];
    assert_eq!(*settled, serde_json::json!([]), "{freedom}");

    let plunger = include_str!("../../../examples/spring_plunger.datum");
    let all = assembly(plunger, &[]);
    let freedom = of_kind(&all, "freedom")[0];
    let free = &freedom["free_joints"];
    assert_eq!(free.as_array().map(Vec::len), Some(1), "{freedom}");
    assert_eq!(&freedom["free_joints_settled_by_springs"], free);
}

// Value: protects=where the springs find no place to rest, the drive is still named and its motion and
// poses say why there is no answer; fails_when=the drive is gone from the records and a reader takes
// the machine for one without; why_new=it was; seam=none.
#[test]
fn a_drive_is_named_when_the_springs_do_not_settle() {
    // The cap has a hole where the plunger is to stop: only the finished parts show it.
    let source = include_str!("../../../examples/spring_plunger.datum")
        .replace(
            "    let cap = move(box(12mm, 12mm, 4mm), 34mm, 6mm, 0mm);",
            "    let cap = cut(move(box(12mm, 12mm, 4mm), 34mm, 6mm, 0mm), move(cylinder(5mm, 9mm, datum_z()), 35mm, 12mm, -1mm));",
        )
        .replace(
            "    return assembly(base, moving, cap);",
            "    let slide = box(5mm, 5mm, 5mm);
    let side = move(cylinder(1mm, 1mm, datum_z()), 90mm, 0mm, 0mm);
    rail(provide(base.side, Seat { d: 1mm }, side), provide(slide.side, Seat { d: 1.6mm }, cylinder(1mm, 1mm, datum_z())), 0mm, 5mm, 1mm);
    return assembly(base, moving, cap, slide);",
        );
    let all = assembly(&source, &["--poses", "2"]);
    let freedom = of_kind(&all, "freedom")[0];
    assert_eq!(freedom["drives"], serde_json::json!(["rail #1"]));
    let joints = of_kind(&all, "joint");
    let drives: Vec<&Value> = joints.iter().map(|j| &j["is_drive"]).collect();
    assert_eq!(drives, [false, true], "{joints:?}");
    for kind in ["motion", "pose"] {
        let told = of_kind(&all, kind);
        assert_eq!(told.len(), 1, "{told:?}");
        assert_eq!(told[0]["drive"], "rail #1", "{told:?}");
        assert_eq!(told[0]["unit"], "mm", "{told:?}");
        let why = told[0]["reason"].as_str().expect("a reason");
        assert!(why.contains("E0838"), "{kind}: {why}");
    }
    let motion = of_kind(&all, "motion")[0];
    assert_eq!((number(&motion["from"]), number(&motion["to"])), (0.0, 5.0));
    assert_ne!(motion["status"], "pass");
}

/// The plunger with its drive at 4 mm, which goes up to `most`, and nothing asked of its stops.
fn driven_plunger(most: &str) -> String {
    include_str!("../../../examples/spring_plunger.datum")
        .replace(
            "rail(g, c, 0mm, 8mm);",
            &format!("rail(g, c, 0mm, {most}, 4mm);"),
        )
        .replace("    obligation(stop_reaction(stop) >= 3N, fdm);\n", "")
}

// Value: protects=a drive that is pushed on against a stop is told as that: the loops close (there is
// none), the springs, stops and loads find no rest; fails_when=the record and the text blame a loop, and
// a reader looks for a fault in the linkage; seam=none.
#[test]
fn a_drive_past_a_stop_is_no_open_loop() {
    // The cap stops the plunger at 8 mm.
    let dir = design(&driven_plunger("9mm"));
    let args = ["assembly", "d.datum", "--json", "--poses", "2"];
    let all = records(&datum(dir.path(), &args, None));
    let motion = of_kind(&all, "motion")[0];
    assert_eq!(motion["status"], "fail", "{motion}");
    assert_eq!(
        motion["not_closed_at_drive"],
        serde_json::json!([]),
        "{motion}"
    );
    let stuck = motion["not_settled_at_drive"].as_array().expect("values");
    assert!(!stuck.is_empty(), "{motion}");
    assert!(stuck.iter().all(|q| number(q) > 8.0), "{motion}");
    let last = of_kind(&all, "pose")[1];
    assert_eq!(
        (&last["status"], number(&last["drive_value"])),
        (&"fail".into(), 9.0)
    );
    for told in [motion, last] {
        let why = told["reason"].as_str().expect("a reason");
        assert!(why.contains("find no place to rest"), "{why}");
        assert!(why.contains("equilibrium"), "{why}");
    }
    let text = datum(dir.path(), &["assembly", "d.datum"], None).stdout;
    assert!(!text.contains("the loops do not close"), "{text}");
    assert!(
        text.contains("find no place to rest at driver 9.000mm: "),
        "{text}"
    );
}

// Value: protects=a drive that was not swept, because a machine that settles is swept over eight of
// them, is still one: its motion and its poses are not decided and say why; fails_when=it is gone from
// the records, and a reader takes its travel for checked; seam=none.
#[test]
fn a_drive_over_the_budget_is_still_a_drive() {
    let mut more = String::new();
    let mut parts = String::new();
    for k in 0..9 {
        let x = 90 + 20 * k;
        more += &format!(
            "    let s{k} = box(5mm, 5mm, 5mm);
    let side{k} = move(cylinder(1mm, 1mm, datum_z()), {x}mm, 0mm, 0mm);
    rail(provide(base.side{k}, Seat {{ d: 1mm }}, side{k}), provide(s{k}.side, Seat {{ d: 1mm }}, cylinder(1mm, 1mm, datum_z())), 0mm, 5mm, 1mm);\n"
        );
        parts += &format!(", s{k}");
    }
    let source = driven_plunger("8mm").replace(
        "    return assembly(base, moving, cap);",
        &format!("{more}    return assembly(base, moving, cap{parts});"),
    );
    let all = assembly(&source, &["--poses", "2", "--brief"]);
    let names: Vec<String> = (0..10).map(|k| format!("rail #{k}")).collect();
    let freedom = of_kind(&all, "freedom")[0];
    assert_eq!(freedom["drives"], serde_json::json!(names), "{freedom}");
    let joints = of_kind(&all, "joint");
    assert!(joints.iter().all(|j| j["is_drive"] == true), "{joints:?}");
    for name in &names {
        let of = |kind| -> Vec<&Value> {
            let all = of_kind(&all, kind).into_iter();
            all.filter(|r| r["drive"] == *name).collect()
        };
        let (motion, poses) = (of("motion"), of("pose"));
        assert_eq!(motion.len(), 1, "{name}");
        let swept = number(&motion[0]["samples"]) > 0.0;
        assert_eq!(swept, !["rail #8", "rail #9"].contains(&name.as_str()));
        assert_eq!(poses.len(), if swept { 2 } else { 1 }, "{name}");
        if !swept {
            for told in [motion[0], poses[0]] {
                assert_eq!(told["status"], "indeterminate", "{told}");
                let why = told["reason"].as_str().expect("a reason");
                assert!(why.contains("8-driver sweep budget"), "{why}");
            }
            assert_eq!(number(&motion[0]["to"]), 5.0, "{motion:?}");
        }
    }
}

// Value: protects=a part of a moved group that no connector holds is in the records, by name, and decides the exit code;
// fails_when=only the printed report has the bodies of a group; why_new=#463 hands the loose parts out as records;
// seam=none; no_claim=a group that is not proven
#[test]
fn a_loose_body_of_a_group_is_in_the_records() {
    let source = "struct S { d: Length }
fn main() {
    process fdm;
    let plate = box(30mm, 30mm, 5mm);
    let bracket = move(box(4mm, 4mm, 4mm), 7mm, 3mm, 5mm);
    let tail = move(box(4mm, 4mm, 4mm), 15mm, 3mm, 5mm);
    let unit = move(union(bracket, tail), 0mm, 0mm, 0mm);
    glue(provide(plate.a, S { d: 1mm }, move(cylinder(0.5mm, 0.2mm, datum_z()), 9mm, 5mm, 5mm)),
        provide(bracket.a, S { d: 1mm }, move(cylinder(0.5mm, 0.2mm, datum_z()), 9mm, 5mm, 5mm)));
    emit assembly(plate, unit);
}";
    let dir = design(source);
    let run = datum(dir.path(), &["assembly", "d.datum", "--json"], None);
    assert_eq!(run.exit, 1, "{} {}", run.stdout, run.stderr);
    let all = records(&run);
    let not_held = &of_kind(&all, "freedom")[0]["not_held"];
    assert_eq!(not_held.as_array().map(Vec::len), Some(1), "{not_held}");
    assert_eq!(not_held[0]["part"], "unit/tail", "{not_held}");
    assert_eq!(not_held[0]["status"], "fail", "{not_held}");
    assert_eq!(not_held[0]["reason"], "no path to ground", "{not_held}");
    let checks = of_kind(&all, "check");
    let told = checks.iter().any(|c| {
        let text = c["text"].as_str().unwrap_or_default();
        c["check"] == "loose parts" && text.contains("part #2 (no path to ground)")
    });
    assert!(told, "{checks:?}");
}

#[test]
fn an_assumed_cap_limits_the_claim_and_the_motion() {
    let source = lever(FAR, "0.1", "")
        .replace("glue(provide(base.top", "assume(link(provide(base.top")
        .replace(
            "pin(4mm, 11mm, 1mm)));",
            "pin(4mm, 11mm, 1mm))), \"cap is bonded\");",
        );
    let records = assembly(&source, &[]);
    let claims = of_kind(&records, "retention");
    assert_eq!(claims.len(), 2, "{records:?}");
    assert!(
        claims
            .iter()
            .any(|r| r["held_by"] == "head" && r["basis"] == "assumed"),
        "{claims:?}"
    );
    let motion = of_kind(&records, "motion");
    assert!(motion.iter().any(|r| r["basis"] == "assumed"), "{motion:?}");
    let text = datum(design(&source).path(), &["assembly", "d.datum"], None);
    assert_eq!(text.exit, 0, "{} {}", text.stdout, text.stderr);
    assert!(
        !text.stdout.contains("RETAINED: part #1"),
        "{}",
        text.stdout
    );
}
