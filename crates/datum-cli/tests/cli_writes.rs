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
