//! Whoever writes or removes a file of the user's asks here first: a file that the design is made
//! from stays as it is (E0510).

use std::path::{Path, PathBuf};

/// `Ok` when none of `targets` is a file that `design` is made from: its `.datum` files and those
/// it imports, the STL, STEP and font files it names and what a STEP file loads, the project file,
/// the name registry and the printer calibration. `Err` names every target that is one, as the
/// caller spells it, and says to name another `instead` (`file`, `folder`).
pub(crate) fn keep_sources(
    design: &Path,
    targets: &[PathBuf],
    instead: &str,
) -> Result<(), String> {
    // A target that is not there yet is nobody's source.
    let there: Vec<(&PathBuf, Identity)> = (targets.iter())
        .filter_map(|t| Some((t, Identity::of(t)?)))
        .collect();
    if there.is_empty() {
        return Ok(());
    }
    let sources: Vec<Identity> = (sources(design).iter())
        .filter_map(|s| Identity::of(s))
        .collect();
    let hit: Vec<String> = (there.iter())
        .filter(|(_, target)| sources.iter().any(|s| s.same_file(target)))
        .map(|(path, _)| format!("`{}`", path.display()))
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
    fn of(path: &Path) -> Option<Self> {
        let meta = std::fs::metadata(path).ok()?;
        Some(Identity {
            path: std::fs::canonicalize(path).ok()?,
            #[cfg(unix)]
            disk: {
                use std::os::unix::fs::MetadataExt as _;
                (meta.dev(), meta.ino())
            },
        })
        .filter(|_| meta.is_file())
    }

    fn same_file(&self, other: &Identity) -> bool {
        #[cfg(unix)]
        if self.disk == other.disk {
            return true;
        }
        self.path == other.path
    }
}
