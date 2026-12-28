//! Whoever writes or removes a file of the user's asks here first: a file that the design is made
//! from stays as it is (E0510).

use std::path::{Path, PathBuf};

use datum_core::module::canonicalize_existing_prefix;

/// Call before writing or removing `targets`, and as late as that can be done. `Ok` when none of
/// them is a file that `design` is made from: its `.datum` files and those it imports, the STL,
/// STEP and font files it names and what a STEP file loads, the project file, the name registry and
/// the printer calibration. A target that is a pipe or a device is refused too; a folder in the way
/// is left to the writer. `Err` names the targets as the caller spells them and says to name
/// another `instead` (`file`, `folder`).
pub(crate) fn keep_sources(
    design: &Path,
    targets: &[PathBuf],
    instead: &str,
) -> Result<(), String> {
    // A target that is not there yet is nobody's source. `new/../out` is `out`, also while `new`
    // is still to be made.
    let there: Vec<(&PathBuf, PathBuf, std::fs::Metadata)> = (targets.iter())
        .filter_map(|t| {
            let at = canonicalize_existing_prefix(t);
            let meta = std::fs::metadata(&at).ok()?;
            (!meta.is_dir()).then_some((t, at, meta))
        })
        .collect();
    if let Some((path, ..)) = there.iter().find(|(.., meta)| !meta.is_file()) {
        return Err(format!(
            "`{}` is no regular file: name another {instead}",
            path.display()
        ));
    }
    if there.is_empty() {
        return Ok(());
    }
    let sources: Vec<Identity> = (sources(design).into_iter())
        .filter_map(|s| {
            let meta = std::fs::metadata(&s).ok()?;
            Some(Identity::of(std::fs::canonicalize(s).ok()?, &meta))
        })
        .collect();
    let hit: Vec<String> = (there.into_iter())
        .filter(|(_, at, meta)| {
            let target = Identity::of(at.clone(), meta);
            sources.iter().any(|s| s.same_file(&target))
        })
        .map(|(path, ..)| format!("`{}`", path.display()))
        .collect();
    let (is, it) = match hit.len() {
        0 => return Ok(()),
        1 => ("is", "it"),
        _ => ("are", "them"),
    };
    Err(format!(
        "{} {is} read by the design: move {it} away or name another {instead}",
        hit.join(", ")
    ))
}

fn sources(design: &Path) -> Vec<PathBuf> {
    // The parser recurses over the source.
    let loaded = crate::on_compile_stack(|| datum_core::module::load(design));
    let mut source = String::new();
    let mut files = loaded.files;
    let project = datum_core::naming::load_project(design, &mut source, &mut files);
    let mut all = vec![design.to_path_buf()];
    all.extend(files.iter().map(|f| PathBuf::from(&f.path)));
    all.extend(project.map(|(p, _)| p.registry_path));
    all.extend(datum_core::calibration::discover::find_file(design));
    let assets = loaded.asset_paths.into_iter().map(|a| a.file);
    #[cfg(feature = "occt")]
    {
        let (step, other): (Vec<_>, Vec<_>) = assets.partition(|file| {
            let ext = file.extension().and_then(|e| e.to_str()).unwrap_or("");
            ext.eq_ignore_ascii_case("step") || ext.eq_ignore_ascii_case("stp")
        });
        let loads = crate::sources::Source::imported(step);
        all.extend(loads.into_iter().map(|s| s.path));
        all.extend(other);
    }
    #[cfg(not(feature = "occt"))]
    all.extend(assets);
    all
}

/// What makes two paths one file: where they lead, or the same file on the same disk (a hard
/// link, another case where the file system ignores it).
struct Identity {
    path: PathBuf,
    #[cfg(unix)]
    disk: (u64, u64),
}

impl Identity {
    fn of(path: PathBuf, _meta: &std::fs::Metadata) -> Self {
        Identity {
            path,
            #[cfg(unix)]
            disk: {
                use std::os::unix::fs::MetadataExt as _;
                (_meta.dev(), _meta.ino())
            },
        }
    }

    fn same_file(&self, other: &Identity) -> bool {
        #[cfg(unix)]
        if self.disk == other.disk {
            return true;
        }
        self.path == other.path
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    #[test]
    fn a_pipe_is_no_file_to_write_over() {
        let dir = tempfile::tempdir().unwrap();
        let pipe = dir.path().join("pipe.stl");
        let made = std::process::Command::new("mkfifo").arg(&pipe).status();
        assert!(made.unwrap().success());
        let design = dir.path().join("d.datum");
        let why = keep_sources(&design, std::slice::from_ref(&pipe), "file").unwrap_err();
        assert!(why.ends_with("pipe.stl` is no regular file: name another file"));
    }
}
