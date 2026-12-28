//! `datum assembly --bodies DIR`: one STL for each body of a machine, where it stands. Requires the
//! default `occt` feature.

use std::path::Path;
use std::process::Command;

use serde_json::Value;

fn datum(dir: &Path, args: &[&str]) -> (i32, String) {
    let store = dir.join("store");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", store)
        .output()
        .expect("run datum");
    let said = [out.stdout, out.stderr].concat();
    let said = String::from_utf8(said).expect("UTF-8");
    (out.status.code().expect("an exit code"), said)
}

fn design(source: &str) -> tempfile::TempDir {
    let dir = tempfile::tempdir().expect("a directory");
    std::fs::write(dir.path().join("d.datum"), source).expect("write the design");
    dir
}

fn records(said: &str, kind: &str) -> Vec<Value> {
    (said.lines())
        .filter_map(|l| serde_json::from_str::<Value>(l).ok())
        .filter(|r| r["kind"] == kind)
        .collect()
}

type Point = [f64; 3];

/// The triangles of a binary STL.
fn triangles(path: &Path) -> Vec<[Point; 3]> {
    let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("{path:?}: {e}"));
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    assert_eq!(bytes.len(), 84 + 50 * count, "{path:?}");
    let float = |at: usize| f64::from(f32::from_le_bytes(bytes[at..at + 4].try_into().unwrap()));
    (0..count)
        .map(|t| {
            let corner =
                |k: usize| std::array::from_fn(|i| float(84 + 50 * t + 12 + 12 * k + 4 * i));
            [corner(0), corner(1), corner(2)]
        })
        .collect()
}

fn volume(all: &[[Point; 3]]) -> f64 {
    let of = |[a, b, c]: &[Point; 3]| {
        a[0] * (b[1] * c[2] - b[2] * c[1])
            + a[1] * (b[2] * c[0] - b[0] * c[2])
            + a[2] * (b[0] * c[1] - b[1] * c[0])
    };
    all.iter().map(of).sum::<f64>() / 6.0
}

fn names(dir: &Path) -> Vec<String> {
    let mut all: Vec<String> = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("{dir:?}: {e}"))
        .map(|f| f.unwrap().file_name().into_string().unwrap())
        .collect();
    all.sort();
    all
}

/// A lever of two glued blocks on a hinge that leans, a slider on the lever; two parts are called
/// `block`.
const HINGE: &str = "struct Pin { d: Length }
fn pin(d: Length) -> Solid { return cylinder(d, 6mm, datum_z()); }
fn leaning(d: Length) -> Solid { return move(rotate(pin(d), 3, 1, 0, 40deg), 12mm, 7mm, 30mm); }
fn along(d: Length, z: Length) -> Solid { return move(rotate(pin(d), 0, 1, 0, 90deg), 0mm, 0mm, z); }
fn tip() -> Solid {
    let block = box(5mm, 6mm, 7mm);
    provide(block.foot, Pin { d: 2mm }, pin(2mm));
    return block;
}
fn rider() -> Solid {
    let block = box(8mm, 3mm, 2mm);
    provide(block.way, Pin { d: 2.2mm }, along(2.2mm, 0mm));
    return block;
}
fn m() -> Part {
    let base = box(40mm, 20mm, 10mm);
    let lever = box(30mm, 4mm, 3mm);
    let end = tip();
    let slider = rider();
    pivot(provide(base.axle, Pin { d: 2mm }, leaning(2mm)), provide(lever.bore, Pin { d: 2.2mm }, pin(2.2mm)), -20deg, 300deg, AT);
    glue(provide(lever.end, Pin { d: 2mm }, move(pin(2mm), 20mm, 0mm, 3mm)), end.foot);
    rail(provide(lever.way, Pin { d: 2mm }, along(2mm, 9mm)), slider.way, 0mm, 15mm, 4mm);
    return assembly(base, lever, end, slider);
}
fn main() { process fdm; emit m(); }
";

/// `p` turned about the axis through the origin, then shifted, as docs/CLI.md says it.
fn moved(p: Point, body: &Value) -> Point {
    let three = |v: &Value| -> Point { std::array::from_fn(|i| v[i].as_f64().expect("a number")) };
    let (shift, n) = (three(&body["shift_mm"]), three(&body["turn_axis"]));
    let (s, c) = body["turn_deg"]
        .as_f64()
        .expect("a turn")
        .to_radians()
        .sin_cos();
    let dot: f64 = (0..3).map(|i| n[i] * p[i]).sum();
    let cross = [
        n[1] * p[2] - n[2] * p[1],
        n[2] * p[0] - n[0] * p[2],
        n[0] * p[1] - n[1] * p[0],
    ];
    std::array::from_fn(|i| c * p[i] + s * cross[i] + (1.0 - c) * dot * n[i] + shift[i])
}

// Value: protects=a body's STL moved by its pose is the STL of the machine built in that pose, for a
// leaning hinge and a slider on it, and every file has the volume of its parts; fails_when=the pose
// is told the other way round or about another point, or the files stand in the parts' own places;
// why_new=no test tied the two together; seam=none; no_claim=bodies whose parts overlap.
#[test]
fn a_body_moved_by_its_pose_is_the_body_built_there() {
    // 320 deg in 5 steps: the machine built at 0 deg, posed at 140 and at 300.
    let built = |at: &str| {
        let dir = design(&HINGE.replace("AT", at));
        let args = [
            "assembly", "d.datum", "--json", "--poses", "5", "--bodies", "out",
        ];
        let (_, said) = datum(dir.path(), &args);
        (dir, said)
    };
    let (home, said) = built("0deg");
    let bodies = records(&said, "body");
    let told: Vec<(&str, usize)> = (bodies.iter())
        .map(|b| {
            (
                b["body"].as_str().unwrap(),
                b["parts"].as_array().unwrap().len(),
            )
        })
        .collect();
    assert_eq!(
        told,
        [("base", 1), ("lever", 2), ("slider", 1)],
        "{bodies:?}"
    );
    assert_eq!(
        names(&home.path().join("out")),
        ["base.stl", "lever.stl", "slider.stl"]
    );
    for (b, want) in bodies.iter().zip([8000.0, 360.0 + 210.0, 48.0]) {
        let file = home.path().join(b["stl"].as_str().expect("a file"));
        let all = triangles(&file);
        assert_eq!(b["triangles"], all.len(), "{b}");
        assert!(
            (volume(&all) - want).abs() < 1e-3 * want,
            "{b}: {}",
            volume(&all)
        );
        assert!(
            (b["volume_mm3"].as_f64().unwrap() - want).abs() < 1e-6 * want,
            "{b}"
        );
    }
    let poses = records(&said, "pose");
    for (at, value) in [("140deg", 140.0), ("300deg", 300.0)] {
        let pose = (poses.iter())
            .find(|p| {
                p["drive"] == "pivot #0"
                    && p["drive_value"]
                        .as_f64()
                        .is_some_and(|q| (q - value).abs() < 1e-9)
            })
            .unwrap_or_else(|| panic!("{poses:?}"));
        let (there, said) = built(at);
        // (The source counts on past half a turn, and so does the report.)
        let joints = records(&said, "joint");
        assert_eq!(
            joints[0]["value"].as_f64().map(f64::round),
            Some(value),
            "{joints:?}"
        );
        for body in pose["bodies"].as_array().unwrap() {
            let file = format!("out/{}.stl", body["body"].as_str().unwrap());
            let (from, to) = (
                triangles(&home.path().join(&file)),
                triangles(&there.path().join(&file)),
            );
            let to: Vec<Point> = to.into_iter().flatten().collect();
            for p in from.into_iter().flatten() {
                let p = moved(p, body);
                let near = |q: &Point| (0..3).all(|i| (p[i] - q[i]).abs() < 2e-5);
                assert!(to.iter().any(near), "{at}, {file}: {p:?} by {body}");
            }
        }
    }
}

/// A box without its top, on a block that rides on a base.
fn open_box(dir: &Path) {
    let c = |i: usize| {
        [
            10.0 * (i & 1) as f64,
            10.0 * (i >> 1 & 1) as f64,
            10.0 * (i >> 2) as f64,
        ]
    };
    let sides = [
        [0, 2, 3, 1],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let mut s = String::from("solid open\n");
    for [p, q, r, t] in sides {
        for three in [[p, q, r], [p, r, t]] {
            s += "facet normal 0 0 0\nouter loop\n";
            for i in three {
                let [x, y, z] = c(i);
                s += &format!("vertex {x} {y} {z}\n");
            }
            s += "endloop\nendfacet\n";
        }
    }
    s += "endsolid open\n";
    std::fs::write(dir.join("open.stl"), s).expect("write the mesh");
}

// Value: protects=a body that is not closed is named with its reason and has no file, nor one of an
// earlier run, and the others are written; two parts of one name get two files; a write that fails
// leaves the files that were there; fails_when=an open mesh goes out as a body, an old file passes
// for the body of this run, or half of the files are new; why_new=the option is new; seam=none.
#[test]
fn what_is_not_closed_is_named_and_a_failed_write_changes_nothing() {
    let source = |tray: &str, size: &str| {
        format!(
            "import_geometry open \"open.stl\";
struct Pin {{ d: Length }}
fn pin(d: Length) -> Solid {{ return cylinder(d, 6mm, datum_z()); }}
fn cube() -> Solid {{ let block = box({size}, 5mm, 5mm); provide(block.foot, Pin {{ d: 2.2mm }}, pin(2.2mm)); return block; }}
fn m() -> Part {{
    let base = box(40mm, 20mm, 10mm);
    let tray = {tray};
    let left = cube();
    let right = cube();
    glue(provide(left.top, Pin {{ d: 2mm }}, move(pin(2mm), 0mm, 0mm, 5mm)), provide(tray.under, Pin {{ d: 2mm }}, pin(2mm)));
    pivot(provide(base.a, Pin {{ d: 2mm }}, move(pin(2mm), 0mm, 0mm, 20mm)), left.foot, 0deg, 5deg);
    pivot(provide(base.b, Pin {{ d: 2mm }}, move(pin(2mm), 30mm, 0mm, 20mm)), right.foot, 0deg, 5deg);
    return assembly(base, left, tray, right);
}}
fn main() {{ process fdm; emit m(); }}
"
        )
    };
    let closed = source("box(10mm, 10mm, 10mm)", "5mm");
    let dir = design(&closed);
    open_box(dir.path());
    let args = ["assembly", "d.datum", "--json", "--bodies", "out"];
    let run = || datum(dir.path(), &args);
    let out = dir.path().join("out");
    let bytes = |name: &str| std::fs::read(out.join(name)).ok();

    // Twice into one folder, and never answered from the store: the files are what was asked for.
    let (_, said) = run();
    let stems: Vec<Value> = records(&said, "body")
        .iter()
        .map(|b| b["body"].clone())
        .collect();
    assert_eq!(names(&out).len(), 3, "{stems:?}: {:?}", names(&out));
    let first = bytes("base.stl").expect("a file");
    std::fs::remove_file(out.join("base.stl")).expect("remove it");
    run();
    assert_eq!(bytes("base.stl"), Some(first.clone()));

    // An open mesh on one of them: that body has no file any more.
    std::fs::write(dir.path().join("d.datum"), source("open", "5mm")).expect("write");
    let (_, said) = run();
    let bodies = records(&said, "body");
    let left_out: Vec<&Value> = bodies.iter().filter(|b| b["stl"].is_null()).collect();
    assert_eq!((bodies.len(), left_out.len()), (3, 1), "{bodies:?}");
    let why = left_out[0]["reason"].as_str().expect("a reason");
    assert!(why.contains("open surface"), "{why}");
    assert!(left_out[0]["volume_mm3"].is_null(), "{bodies:?}");
    assert_eq!(names(&out).len(), 2, "{:?}", names(&out));
    let text = datum(dir.path(), &["assembly", "d.datum", "--bodies", "out"]).1;
    assert!(text.contains("NOT WRITTEN: "), "{text}");

    // A folder stands where a file has to go: nothing changes, not even the files before it.
    let name = names(&out)
        .into_iter()
        .find(|n| n != "base.stl")
        .expect("another file");
    std::fs::remove_file(out.join(&name)).expect("remove it");
    std::fs::create_dir(out.join(&name)).expect("a folder");
    std::fs::write(out.join(&name).join("kept"), "").expect("a file in it");
    let other = source("open", "6mm").replace("box(40mm", "box(41mm");
    std::fs::write(dir.path().join("d.datum"), other).expect("write");
    let (code, said) = run();
    assert_eq!(code, 1, "{said}");
    assert!(said.contains("E0510"), "{said}");
    assert_eq!(bytes("base.stl"), Some(first));
    assert_eq!(names(&out).len(), 2, "{:?}", names(&out));
}

// Value: protects=the folder holds one machine: two emitted ones are refused before anything is
// written; fails_when=the second overwrites the first; why_new=the option is new; seam=none.
#[test]
fn two_machines_do_not_go_into_one_folder() {
    let pair = |name: &str, size: u8| {
        format!(
            "fn {name}() -> Part {{
    let a = box({size}mm, 5mm, 5mm);
    let b = box({size}mm, 5mm, 5mm);
    glue(provide(a.top, Pin {{ d: 2mm }}, move(foot(), 2mm, 2mm, 5mm)), provide(b.foot, Pin {{ d: 2mm }}, move(foot(), 2mm, 2mm, 0mm)));
    return assembly(a, b);
}}
"
        )
    };
    let source = format!(
        "struct Pin {{ d: Length }}
fn foot() -> Solid {{ return cylinder(2mm, 1mm, datum_z()); }}
{}{}fn main() {{ process fdm; emit m(); emit n(); }}
",
        pair("m", 5),
        pair("n", 6)
    );
    let dir = design(&source);
    let (code, said) = datum(dir.path(), &["assembly", "d.datum", "--bodies", "out"]);
    assert_eq!(code, 2, "{said}");
    assert!(said.contains("`--bodies out` is ambiguous"), "{said}");
    assert!(!dir.path().join("out").exists());
}

/// A box that turns on a base; `TRAY` is glued on top of it.
const TURNING: &str = "MORE struct Pin { d: Length }
fn pin(d: Length) -> Solid { return cylinder(d, 6mm, datum_z()); }
fn m() -> Part {
    let base = box(40mm, 20mm, 10mm);
    let block = box(5mm, 5mm, SIZE);
    let tray = TRAY;
    pivot(provide(base.a, Pin { d: 2mm }, move(pin(2mm), 0mm, 0mm, 20mm)), provide(block.foot, Pin { d: 2.2mm }, pin(2.2mm)), 0deg, 5deg);
    pivot(provide(base.b, Pin { d: 2mm }, move(pin(2mm), 30mm, 0mm, 20mm)), provide(tray.foot, Pin { d: 2.2mm }, pin(2.2mm)), 0deg, 5deg);
    return assembly(base, block, tray);
}
fn main() { process fdm; emit m(); }
";

fn turning(size: &str, tray: &str, more: &str) -> String {
    let source = TURNING.replace("SIZE", size).replace("TRAY", tray);
    source.replace("MORE", more)
}

/// The block's file, written over by none but the design that wrote it.
fn block_of(dir: &Path) -> Vec<u8> {
    std::fs::read(dir.join("block.stl")).expect("the block's file")
}

// Value: protects=a user's file: `--bodies` replaces and removes only what an earlier export of this
// design wrote and nobody changed since, never a file the design reads, and says which file is in the
// way before it writes any; fails_when=a mesh the design imports, a hand-made or changed STL or another
// design's body is gone after a run; why_new=every file of a body's name was taken for our own;
// seam=none.
#[test]
fn a_file_that_is_not_this_exports_is_left_alone() {
    let boxed = "box(10mm, 10mm, 10mm)";
    let run =
        |dir: &Path, out: &str| datum(dir, &["assembly", "d.datum", "--json", "--bodies", out]);
    let refused = |dir: &Path, out: &str, file: &str, why: &str| {
        let before = std::fs::read(dir.join(out).join(file)).expect("a file");
        let others = names(&dir.join(out));
        let (code, said) = run(dir, out);
        assert_eq!(code, 1, "{why}: {said}");
        let named = (said.lines()).any(|l| l.contains("E0510") && l.contains(file));
        assert!(named, "{why}: {said}");
        let after = std::fs::read(dir.join(out).join(file)).expect("the file is still there");
        assert!(before == after, "{why}: {file} was changed");
        assert_eq!(names(&dir.join(out)), others, "{why}");
    };

    // The mesh of an open body has the name its STL would have.
    let import = "import_geometry open \"tray.stl\";\n";
    let dir = design(&turning("5mm", "open", import));
    let at = dir.path();
    open_box(at);
    std::fs::rename(at.join("open.stl"), at.join("tray.stl")).expect("rename");
    let mesh = std::fs::read(at.join("tray.stl")).expect("the mesh");
    for _ in 0..2 {
        let (_, said) = run(at, ".");
        assert!(at.join("tray.stl").exists(), "{said}");
        assert!(
            std::fs::read(at.join("tray.stl")).unwrap() == mesh,
            "{said}"
        );
        let bodies = records(&said, "body");
        let tray = bodies.iter().find(|b| b["body"] == "tray").expect("tray");
        assert!(tray["stl"].is_null(), "{tray}");
        assert!(at.join("block.stl").exists(), "{said}");
    }

    // Somebody's own file, then a second design's, then one of ours that was changed.
    let dir = design(&turning("5mm", boxed, ""));
    let at = dir.path();
    std::fs::create_dir(at.join("out")).expect("a folder");
    std::fs::write(at.join("out/block.stl"), "mine").expect("write");
    refused(at, "out", "block.stl", "a hand-made file");
    std::fs::remove_file(at.join("out/block.stl")).expect("remove it");
    run(at, "out");
    let first = block_of(&at.join("out"));
    std::fs::write(at.join("e.datum"), turning("6mm", boxed, "")).expect("write");
    let (code, said) = datum(at, &["assembly", "e.datum", "--bodies", "out"]);
    assert_eq!(code, 1, "{said}");
    assert!(block_of(&at.join("out")) == first, "{said}");
    // One of the same name in another folder is another design.
    std::fs::create_dir(at.join("other")).expect("a folder");
    std::fs::write(at.join("other/d.datum"), turning("6mm", boxed, "")).expect("write");
    let (code, said) = datum(at, &["assembly", "other/d.datum", "--bodies", "out"]);
    assert_eq!(code, 1, "{said}");
    assert!(said.contains("E0510"), "{said}");
    assert!(block_of(&at.join("out")) == first, "{said}");
    // A folder that is not there yet and leads back is this folder.
    std::fs::write(at.join("out/block.stl"), "mine").expect("write");
    let (code, said) = run(at, "new/../out");
    assert_eq!(code, 1, "{said}");
    assert!(said.contains("E0510"), "{said}");
    assert_eq!(block_of(&at.join("out")), b"mine", "{said}");
    assert!(!at.join("new").exists());
    // The mark is that of one body and of a whole file.
    std::fs::copy(at.join("out/tray.stl"), at.join("out/block.stl")).expect("copy");
    refused(at, "out", "block.stl", "the file of another body");
    let mut header = first.clone();
    assert_eq!(header[79], 0);
    header[79] = b' ';
    std::fs::write(at.join("out/block.stl"), &header).expect("write");
    refused(at, "out", "block.stl", "an export whose header was changed");
    std::fs::write(at.join("out/block.stl"), &first).expect("write");
    // (Its own files a design writes over.)
    std::fs::write(at.join("d.datum"), turning("7mm", boxed, "")).expect("write");
    let (_, said) = run(at, "out");
    let second = block_of(&at.join("out"));
    assert!(second != first, "{said}");
    let mut changed = second.clone();
    let last = changed.len() - 10;
    changed[last] ^= 1;
    std::fs::write(at.join("out/block.stl"), &changed).expect("write");
    refused(at, "out", "block.stl", "a changed export");
    std::fs::write(at.join("out/block.stl"), &second).expect("write");

    // A body of an earlier export that the design imports now.
    let import = "import_geometry was \"out/tray.stl\";\n";
    std::fs::write(at.join("d.datum"), turning("5mm", "was", import)).expect("write");
    refused(at, "out", "tray.stl", "a file the design reads");

    // Such a one is not removed either when its body is left out.
    let import = "import_geometry was \"out/tray.stl\";\nimport_geometry open \"open.stl\";\n";
    std::fs::write(at.join("d.datum"), turning("5mm", "open", import)).expect("write");
    open_box(at);
    let earlier = std::fs::read(at.join("out/tray.stl")).expect("the earlier body");
    let (_, said) = run(at, "out");
    let bodies = records(&said, "body");
    let tray = bodies.iter().find(|b| b["body"] == "tray").expect("tray");
    let why = tray["reason"].as_str().expect("a reason");
    assert!(
        why.contains("open surface") && why.contains("read by the design"),
        "{why}"
    );
    assert!(
        std::fs::read(at.join("out/tray.stl")).ok() == Some(earlier),
        "{said}"
    );
}

// Value: protects=a write that fails does not hide what was measured: a machine that fails keeps exit
// 1 and says both; fails_when=a script that reads the exit code takes a collision for a wrong folder
// (exit 2), or the failure is not told; why_new=the failed write ended the command; seam=none.
#[test]
fn a_failed_write_is_told_beside_the_verdict() {
    let source = |post: &str, least: &str| {
        format!(
            "struct Pin {{ d: Length }}
fn pin(d: Length, z: Length, h: Length) -> Solid {{ return move(cylinder(d, h, datum_z()), 0mm, 0mm, z); }}
fn m() -> Part {{
    let base = fuse(move(box(60mm, 30mm, 5mm), -15mm, -15mm, 0mm), pin(4mm, 0mm, 11mm), {post});
    let lever = cut(move(box(30mm, 8mm, 5mm), -4mm, -4mm, 5.5mm), pin(4.6mm, 0mm, 20mm));
    let head = pin(9mm, 11mm, 2mm);
    pivot(provide(base.axle, Pin {{ d: 4mm }}, pin(4mm, 5mm, 6mm)), provide(lever.bore, Pin {{ d: 4.6mm }}, pin(4.6mm, 5mm, 6mm)), 0deg, 60deg);
    glue(provide(base.top, Pin {{ d: 4mm }}, pin(4mm, 11mm, 1mm)), provide(head.under, Pin {{ d: 4mm }}, pin(4mm, 11mm, 1mm)));
    obligation(clearance(lever, base) >= {least}mm, fdm);
    return assembly(base, lever, head);
}}
fn main() {{ process fdm; emit m(); }}
"
        )
    };
    let far = "move(box(3mm, 3mm, 20mm), 40mm, -14mm, 0mm)";
    let near = "move(box(3mm, 3mm, 20mm), 12mm, 11mm, 0mm)";
    for (post, least, exit, last) in [
        (near, "0.1", 1, "motion fails"),
        (far, "5", 1, "clearance(lever, base) >= 5mm"),
        (far, "0.1", 2, ""),
    ] {
        let dir = design(&source(post, least));
        std::fs::write(dir.path().join("taken"), "a file").expect("write");
        std::fs::create_dir(dir.path().join("taken.step")).expect("a folder");
        for more in [["--bodies", "taken"], ["-o", "taken.step"]] {
            let args = [&["assembly", "d.datum"][..], &more].concat();
            let (code, said) = datum(dir.path(), &args);
            // (An STL that cannot be written and a STEP that cannot have codes of their own.)
            let exit = if more[0] == "-o" { 1 } else { exit };
            assert_eq!(code, exit, "{more:?}: {said}");
            assert!(said.contains(last), "{more:?}: {said}");
            let failed = if more[0] == "-o" { "E0502" } else { "E0508" };
            assert!(said.contains(failed), "{more:?}: {said}");
            assert!(!said.contains("OK: assembly"), "{more:?}: {said}");
        }
    }
}

// Value: protects=the STL of a body with a printed leaf is what stands there: the leaf bent as it is
// at that place, not as it is printed; fails_when=a program that checks the machine by its STLs finds
// the relaxed leaf in the way; why_new=the mesh was taken before the leaf was bent; seam=none.
#[test]
fn a_bent_leaf_is_written_bent() {
    let leaf = include_str!("../../../examples/printed_leaf_spring.datum");
    let dir = design(&leaf.replace("4mm, 4.5mm, 4.5mm", "4mm, 4.5mm, 4mm"));
    let (code, said) = datum(dir.path(), &["assembly", "d.datum", "--bodies", "out"]);
    assert_eq!(code, 0, "{said}");
    // Where the vertical line at (38, 16) meets the host, as the assembled STEP has it.
    let mut hits: Vec<f64> = triangles(&dir.path().join("out/base.stl"))
        .into_iter()
        .filter_map(|[a, b, c]| {
            let side =
                |p: Point, q: Point| (q[0] - p[0]) * (16.01 - p[1]) - (q[1] - p[1]) * (38.0 - p[0]);
            let of = [side(b, c), side(c, a), side(a, b)];
            let all: f64 = of.iter().sum();
            let inside = of.iter().all(|x| x * all > 0.0);
            inside.then(|| (of[0] * a[2] + of[1] * b[2] + of[2] * c[2]) / all)
        })
        .collect();
    hits.sort_by(f64::total_cmp);
    assert!(
        [1.0007, 3.9993]
            .iter()
            .all(|z| hits.iter().any(|h| (h - z).abs() < 0.02)),
        "{hits:?}"
    );
}

// Value: protects=`-o` and `--bodies` write both or neither, and the STEP does not get at a file through a
// link that is protected: one the design is made from, one that is in the way of a body; fails_when=a
// refused `--bodies` is followed by a STEP written over the user's file, or a mesh the design imports is
// replaced by a machine; seam=none.
#[cfg(unix)]
#[test]
fn a_step_does_not_replace_what_is_protected() {
    use std::os::unix::fs::symlink;
    let boxed = "box(10mm, 10mm, 10mm)";
    let dir = design(&turning("5mm", boxed, ""));
    let at = dir.path();
    let step = |more: &[&str]| {
        let args = [&["assembly", "d.datum", "-o", "machine.step"], more].concat();
        datum(at, &args)
    };
    let bodies = ["--bodies", "out"];
    std::fs::create_dir(at.join("out")).expect("a folder");
    std::fs::write(at.join("out/block.stl"), "mine").expect("write");
    let (code, said) = step(&bodies);
    assert_eq!(code, 1, "{said}");
    assert!(!at.join("machine.step").exists(), "{said}");
    symlink("out/block.stl", at.join("machine.step")).expect("a link");
    let (code, said) = step(&bodies);
    assert_eq!(code, 1, "{said}");
    assert_eq!(block_of(&at.join("out")), b"mine", "{said}");
    // The body's own file is no place for the STEP either, also before it is there.
    std::fs::remove_file(at.join("out/block.stl")).expect("remove it");
    let (code, said) = step(&bodies);
    assert_eq!(code, 1, "{said}");
    assert_eq!(names(&at.join("out")), [""; 0], "{said}");
    let (_, said) = datum(at, &["assembly", "d.datum", "--bodies", "out"]);
    let body = block_of(&at.join("out"));
    let (code, _) = step(&bodies);
    assert_eq!(code, 1, "{said}");
    assert!(block_of(&at.join("out")) == body, "{said}");
    // A mesh and the design itself, with `--bodies` and without.
    let import = "import_geometry open \"open.stl\";\n";
    std::fs::write(at.join("d.datum"), turning("5mm", "open", import)).expect("write");
    open_box(at);
    for source in ["open.stl", "d.datum"] {
        std::fs::remove_file(at.join("machine.step")).expect("remove it");
        symlink(source, at.join("machine.step")).expect("a link");
        let before = std::fs::read(at.join(source)).expect("a source");
        for more in [&[][..], &["--bodies", "fresh"]] {
            let (code, said) = step(more);
            assert_eq!(code, 1, "{said}");
            let named = said.contains("E0510") && said.contains("machine.step");
            assert!(named, "{said}");
            assert!(std::fs::read(at.join(source)).unwrap() == before, "{said}");
            assert!(!at.join("fresh").exists(), "{said}");
        }
    }
    // A link that leads to the design only once the folder of the bodies is there.
    std::fs::remove_file(at.join("machine.step")).expect("remove it");
    symlink("fresh/../d.datum", at.join("machine.step")).expect("a link");
    let before = std::fs::read(at.join("d.datum")).expect("the design");
    let (code, said) = step(&["--bodies", "fresh"]);
    assert_eq!(code, 1, "{said}");
    assert!(said.contains("E0510"), "{said}");
    assert!(
        std::fs::read(at.join("d.datum")).unwrap() == before,
        "{said}"
    );
    assert!(!at.join("fresh").exists(), "{said}");
}

// Value: protects=where a joint fails its proof no body is written, and each says so; fails_when=the
// bodies are missing from the records without a word; seam=none.
#[test]
fn bodies_of_a_joint_that_fails_are_told() {
    let open = "fn main() {
    process fdm;
    let j = ball_joint(10mm, 20deg, 360deg, snap, pla);
    let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
    let cup = cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), move(cylinder(11.5mm, 20mm, datum_z()), 10mm, 0mm, 4mm + j.receiver_bottom));
    cup.material = pla;
    let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
    let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
    hanger.material = pla;
    joint(sock, ball);
    emit assembly(cup, hanger);
}";
    let dir = design(open);
    let (code, said) = datum(
        dir.path(),
        &["assembly", "d.datum", "--json", "--bodies", "out"],
    );
    assert_eq!(code, 1, "{said}");
    let bodies = records(&said, "body");
    assert_eq!(bodies.len(), 2, "{said}");
    for body in bodies {
        assert!(
            body["stl"].is_null() && body["reason"].is_string(),
            "{body}"
        );
    }
    assert!(!dir.path().join("out").exists());
}
