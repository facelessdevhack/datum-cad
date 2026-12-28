//! No command writes over a file that the design is made from: E0510, and nothing is written.
#![cfg(feature = "occt")]

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Command;

fn datum(dir: &Path, args: &[&str]) -> (i32, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .output()
        .expect("run datum");
    let said = [out.stdout, out.stderr].concat();
    (
        out.status.code().expect("an exit code"),
        String::from_utf8_lossy(&said).into_owned(),
    )
}

/// Everything under `dir`, each file with its bytes (a link: with those it leads to).
fn tree(dir: &Path) -> BTreeMap<PathBuf, Vec<u8>> {
    let mut all = BTreeMap::new();
    let mut open = vec![dir.to_path_buf()];
    while let Some(folder) = open.pop() {
        for entry in std::fs::read_dir(folder).expect("list") {
            let path = entry.expect("entry").path();
            if path.is_dir() {
                all.insert(path.clone(), Vec::new());
                open.push(path);
            } else {
                all.insert(path.clone(), std::fs::read(&path).expect("read"));
            }
        }
    }
    all
}

/// `args` is refused for `named`, and `dir` stays as it is.
fn refused(dir: &Path, args: &[&str], named: &[&str]) {
    let before = tree(dir);
    let (code, said) = datum(dir, args);
    assert_eq!(before, tree(dir), "{args:?} changed the folder:\n{said}");
    assert_eq!(code, 1, "{args:?}:\n{said}");
    assert!(said.contains("[E0510]"), "{args:?}:\n{said}");
    assert!(said.contains("read by the design"), "{args:?}:\n{said}");
    for name in named {
        assert!(said.contains(&format!("`{name}`")), "{args:?}:\n{said}");
    }
}

fn accepted(dir: &Path, args: &[&str]) {
    let (code, said) = datum(dir, args);
    assert_eq!(code, 0, "{args:?}:\n{said}");
}

fn write(dir: &Path, name: &str, text: &str) {
    std::fs::write(dir.join(name), text).expect("write");
}

/// A folder with `d.datum`, which imports `import`, a file that another design wrote.
fn design(import: &str, emits: &str) -> tempfile::TempDir {
    let dir = tempfile::tempdir().expect("tempdir");
    let at = dir.path();
    std::fs::create_dir_all(at.join(import).parent().expect("parent")).expect("mkdir");
    // Outside the design's folder: the loader would read it as a part of the design.
    let maker = tempfile::tempdir().expect("tempdir");
    write(
        maker.path(),
        "blank.datum",
        "fn main() { process fdm; emit box(30mm, 20mm, 5mm); }\n",
    );
    let made = at.join(import);
    accepted(
        maker.path(),
        &["build", "blank.datum", "-o", made.to_str().expect("utf-8")],
    );
    write(
        at,
        "d.datum",
        &format!(
            "import_geometry blank \"{import}\";\n\nfn main() {{\n    process fdm;\n    \
             let tray = box(10mm, 10mm, 10mm);\n    {emits}\n}}\n"
        ),
    );
    dir
}

const TRAY: &str = "emit tray;";

#[test]
fn export_keeps_the_imported_stl() {
    let dir = design("tray.stl", TRAY);
    refused(
        dir.path(),
        &["export", "d.datum", "-o", "."],
        &["./tray.stl"],
    );
}

#[test]
fn build_keeps_the_imported_stl() {
    let dir = design("tray.stl", TRAY);
    refused(
        dir.path(),
        &["build", "d.datum", "-o", "tray.stl"],
        &["tray.stl"],
    );
}

#[test]
fn export_keeps_the_stl_of_a_subfolder() {
    let dir = design("meshes/tray.stl", TRAY);
    refused(
        dir.path(),
        &["export", "d.datum", "-o", "meshes"],
        &["meshes/tray.stl"],
    );
}

#[test]
fn export_keeps_the_imported_step() {
    let dir = design("tray.step", TRAY);
    refused(
        dir.path(),
        &["export", "d.datum", "-o", "."],
        &["./tray.step"],
    );
}

#[test]
fn assembly_and_build_keep_the_imported_step() {
    let dir = design("tray.step", TRAY);
    let at = dir.path();
    refused(
        at,
        &["assembly", "d.datum", "-o", "tray.step"],
        &["tray.step"],
    );
    refused(
        at,
        &["build", "d.datum", "-o", "./tray.step"],
        &["./tray.step"],
    );
}

#[test]
fn a_file_that_the_step_loads_is_a_source() {
    let dir = design("main.step", TRAY);
    let at = dir.path();
    write(at, "part.step", "a component");
    let main = at.join("main.step");
    let step = std::fs::read_to_string(&main).expect("read");
    let named = "#90001=DOCUMENT_FILE('part.step','',$,#90002,'',$);\nENDSEC;\nEND-ISO";
    let step = step.replace("ENDSEC;\nEND-ISO", named);
    assert!(step.contains("part.step"));
    write(at, "main.step", &step);
    let before = std::fs::read(at.join("part.step")).expect("read");
    let (_, said) = datum(at, &["build", "d.datum", "-o", "part.step"]);
    assert_eq!(
        before,
        std::fs::read(at.join("part.step")).expect("read"),
        "{said}"
    );
}

#[test]
fn the_design_is_not_written_over() {
    let dir = design("tray.stl", TRAY);
    let at = dir.path();
    refused(at, &["build", "d.datum", "-o", "d.datum"], &["d.datum"]);
    let picture = ["draw", "d.datum", "--color-by", "part", "-o", "p.png"];
    for source in ["d.datum", "tray.stl"] {
        let mut args = picture.to_vec();
        args.extend(["--legend", source]);
        refused(at, &args, &[source]);
    }
}

#[cfg(unix)]
#[test]
fn many_sources_leave_open_files_for_the_output() {
    let dir = tempfile::tempdir().expect("tempdir");
    let at = dir.path();
    let cube = "fn main() { process fdm; emit box(10mm, 10mm, 10mm); }\n";
    write(at, "d.datum", cube);
    for i in 0..64 {
        write(at, &format!("m{i}.datum"), "// empty\n");
    }
    // In a shell of its own: the limit is that process's alone.
    let out = Command::new("sh")
        .args(["-c", "ulimit -n 64 && exec \"$@\"", "sh"])
        .args([
            env!("CARGO_BIN_EXE_datum"),
            "draw",
            "d.datum",
            "-o",
            "s.svg",
        ])
        .current_dir(at)
        .output()
        .expect("run datum");
    assert!(out.status.success(), "{out:?}");
    assert!(at.join("s.svg").is_file());
}

#[test]
fn the_part_list_keeps_an_imported_file() {
    let dir = design("tray.stl", TRAY);
    write(dir.path(), "datum.toml", "");
    refused(
        dir.path(),
        &["names", "csv", "d.datum", "-o", "tray.stl"],
        &["tray.stl"],
    );
}

#[cfg(unix)]
#[test]
fn a_link_is_the_file_it_leads_to() {
    let dir = design("in/blank.stl", TRAY);
    let at = dir.path();
    std::os::unix::fs::symlink("in/blank.stl", at.join("soft.stl")).expect("symlink");
    std::fs::hard_link(at.join("in/blank.stl"), at.join("hard.stl")).expect("link");
    // An export into a folder where a link of one of its names leads to the source.
    std::fs::create_dir(at.join("out")).expect("mkdir");
    std::os::unix::fs::symlink("../in/blank.stl", at.join("out/tray.stl")).expect("symlink");
    refused(at, &["export", "d.datum", "-o", "out"], &["out/tray.stl"]);
    for name in ["soft.stl", "hard.stl", "in/../in/blank.stl"] {
        refused(at, &["build", "d.datum", "-o", name], &[name]);
    }
    // A drawing is written in place: through the link.
    std::os::unix::fs::symlink("in/blank.stl", at.join("sheet.svg")).expect("symlink");
    refused(at, &["draw", "d.datum", "-o", "sheet.svg"], &["sheet.svg"]);
}

#[test]
fn of_two_parts_none_is_written_when_one_hits() {
    let dir = design(
        "out/tray.stl",
        "let lid = box(8mm, 8mm, 2mm);\n    emit lid;\n    emit tray;",
    );
    refused(
        dir.path(),
        &["export", "d.datum", "-o", "out"],
        &["out/tray.stl"],
    );
}

#[test]
fn an_earlier_exports_file_that_the_design_imports_now_stays() {
    let dir = tempfile::tempdir().expect("tempdir");
    let at = dir.path();
    let body = "fn main() {\n    process fdm;\n    let tray = box(10mm, 10mm, 10mm);\n    \
                emit tray;\n}\n";
    write(at, "d.datum", body);
    accepted(at, &["export", "d.datum", "-o", "out"]);
    // Its own earlier files are replaced as before.
    accepted(at, &["export", "d.datum", "-o", "out"]);
    accepted(at, &["build", "d.datum", "-o", "tray.stl"]);
    accepted(at, &["build", "d.datum", "-o", "tray.stl"]);
    let import = format!("import_geometry was \"out/tray.stl\";\n{body}");
    write(at, "d.datum", &import);
    refused(at, &["export", "d.datum", "-o", "out"], &["out/tray.stl"]);
}

/// `new` is not there: once made, `new/..` is the folder of the design again.
#[test]
fn a_folder_that_is_still_to_be_made_hides_nothing() {
    let dir = design("tray.stl", TRAY);
    let at = dir.path();
    refused(
        at,
        &["export", "d.datum", "-o", "new/.."],
        &["new/../tray.stl"],
    );
    refused(
        at,
        &["build", "d.datum", "-o", "new/../tray.stl"],
        &["new/../tray.stl"],
    );
}

/// The import goes through `out/tray.stl`, a link to a folder: a part file in its place would
/// cut the way to the source.
#[cfg(unix)]
#[test]
fn a_link_on_the_way_to_a_source_stays() {
    let dir = design("inputs/blank.stl", TRAY);
    let at = dir.path();
    std::fs::create_dir(at.join("out")).expect("mkdir");
    std::os::unix::fs::symlink("../inputs", at.join("out/tray.stl")).expect("symlink");
    let through = std::fs::read_to_string(at.join("d.datum")).expect("read");
    let through = through.replace("inputs/blank.stl", "out/tray.stl/blank.stl");
    write(at, "d.datum", &through);
    refused(at, &["export", "d.datum", "-o", "out"], &["out/tray.stl"]);
    let link = std::fs::symlink_metadata(at.join("out/tray.stl")).expect("still there");
    assert!(link.is_symlink());
}

/// `front.png` leads to the design only once `--render` has made its folder.
#[cfg(unix)]
#[test]
fn a_link_that_the_render_folder_completes_is_seen() {
    let dir = tempfile::tempdir().expect("tempdir");
    let at = dir.path();
    let part = "fn main() {\n    process fdm;\n    emit block();\n}\n\n\
                fn block(w: Length = 10mm) -> Solid {\n    return box(w, 10mm, 10mm);\n}\n";
    write(at, "d.datum", part);
    std::os::unix::fs::symlink("new/../d.datum", at.join("front.png")).expect("symlink");
    let (code, said) = datum(
        at,
        &[
            "configure",
            "d.datum",
            "-o",
            "d.gen.datum",
            "--render",
            "new/..",
        ],
    );
    assert_eq!(code, 1, "{said}");
    assert!(said.contains("[E0510]"), "{said}");
    assert_eq!(std::fs::read_to_string(at.join("d.datum")).unwrap(), part);
    assert!(!at.join("view3d.png").exists(), "{said}");
}

/// The loader shows this name with `U+FFFD`; it is the file that counts.
#[cfg(target_os = "linux")]
#[test]
fn a_module_file_whose_name_is_no_utf8_stays() {
    use std::os::unix::ffi::OsStrExt as _;
    let dir = tempfile::tempdir().expect("tempdir");
    let at = dir.path();
    write(
        at,
        "main.datum",
        "fn main() {\n    process fdm;\n    emit cube();\n}\n",
    );
    let helper = at.join(std::ffi::OsStr::from_bytes(b"\xff.datum"));
    let text = "fn cube() -> Solid {\n    return box(10mm, 10mm, 10mm);\n}\n";
    std::fs::write(&helper, text).expect("write");
    std::fs::hard_link(&helper, at.join("sheet.svg")).expect("link");
    let (code, said) = datum(at, &["draw", "main.datum", "-o", "sheet.svg"]);
    assert_eq!(code, 1, "{said}");
    assert!(said.contains("[E0510]"), "{said}");
    assert_eq!(std::fs::read_to_string(helper).unwrap(), text);
}

/// `names csv` reads the project and the registry, so a design that is a pipe is none of its
/// business, and it must not wait for one.
#[cfg(unix)]
#[test]
fn the_part_list_does_not_wait_for_a_design_that_is_a_pipe() {
    let dir = tempfile::tempdir().expect("tempdir");
    let at = dir.path();
    write(at, "datum.toml", "");
    write(at, "list.csv", "an earlier list");
    let made = Command::new("mkfifo").arg(at.join("d.datum")).status();
    assert!(made.expect("mkfifo").success());
    let mut run = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["names", "csv", "d.datum", "-o", "list.csv"])
        .current_dir(at)
        .spawn()
        .expect("run datum");
    let started = std::time::Instant::now();
    let ended = loop {
        if let Some(status) = run.try_wait().expect("wait") {
            break Some(status);
        }
        if started.elapsed().as_secs() > 60 {
            run.kill().expect("kill");
            run.wait().expect("wait");
            break None;
        }
        std::thread::sleep(std::time::Duration::from_millis(50));
    };
    assert!(ended.expect("datum waits for the pipe").success());
}

#[test]
fn the_viewers_build_keeps_the_design() {
    let dir = design("tray.stl", TRAY);
    let at = dir.path();
    let args = ["__display-build", "d.datum", "--out", "."];
    let text = std::fs::read(at.join("d.datum")).expect("read");
    // Its files are beside the design; one of them is another name of it.
    for name in ["sources.json", "summary.json", "body-0.shape"] {
        std::fs::hard_link(at.join("d.datum"), at.join(name)).expect("link");
        let (code, said) = datum(at, &args);
        assert_eq!(code, 1, "{name}:\n{said}");
        assert!(said.contains("[E0510]"), "{name}:\n{said}");
        assert_eq!(text, std::fs::read(at.join("d.datum")).expect("read"));
        std::fs::remove_file(at.join(name)).expect("unlink");
    }
}

/// What takes bytes without keeping them is written to as ever.
#[cfg(unix)]
#[test]
fn a_pipe_and_a_device_take_the_output() {
    let dir = design("tray.stl", TRAY);
    let at = dir.path();
    let picture = ["draw", "d.datum", "--color-by", "part", "-o", "p.png"];
    for (legend, shown) in [("/dev/stdout", "\"color\""), ("/dev/null", "wrote")] {
        let mut args = picture.to_vec();
        args.extend(["--legend", legend]);
        let (code, said) = datum(at, &args);
        assert_eq!(code, 0, "{legend}:\n{said}");
        assert!(said.contains(shown), "{legend}:\n{said}");
    }
    // A sheet into the pipe that stdout is.
    std::os::unix::fs::symlink("/dev/stdout", at.join("sheet.svg")).expect("symlink");
    let (code, said) = datum(at, &["draw", "d.datum", "-o", "sheet.svg"]);
    assert_eq!(code, 0, "{said}");
    assert!(said.contains("<svg"), "{said}");
}

#[test]
fn outputs_beside_the_sources_are_written() {
    let dir = design("tray.stl", "emit tray;");
    let at = dir.path();
    // A name that another design of the folder gives to its own output.
    write(
        at,
        "other.datum",
        "fn main() {\n    process fdm;\n    let beside = box(5mm, 5mm, 5mm);\n    emit beside;\n}\n",
    );
    let other = std::fs::read(at.join("other.datum")).expect("read");
    for _ in 0..2 {
        accepted(at, &["build", "d.datum", "-o", "beside.stl"]);
        accepted(at, &["draw", "d.datum", "-o", "d.svg"]);
    }
    assert_eq!(other, std::fs::read(at.join("other.datum")).expect("read"));
}
