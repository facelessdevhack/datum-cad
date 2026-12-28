//! The one way a command writes a file of the user's: a file that the design was made from stays
//! as it is (E0510).
//!
//! A command takes [`Inputs`] once, right after its compile. Who replaces a file by a rename asks
//! [`keep`] right before; who puts bytes into a file calls [`write`].

use std::collections::BTreeSet;
use std::fs::{File, Metadata, OpenOptions};
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::SystemTime;

use datum_core::module::{canonicalize_existing_prefix, AssetPath};
use datum_core::pipeline::CompileResult;

/// The files that this run made its design from, as they were when it had read them.
#[derive(Clone, Debug, Default)]
pub(crate) struct Inputs {
    files: Vec<Input>,
    /// The symbolic links on the way to them, the files' own names included.
    links: BTreeSet<PathBuf>,
}

#[derive(Clone, Debug)]
struct Input {
    /// Canonical.
    path: PathBuf,
    disk: Option<(u64, u64)>,
    kept: Kept,
}

/// What keeps [`Input::disk`] from being taken for a later file that the disk gives the freed number.
#[derive(Clone, Debug)]
enum Kept {
    /// The file is open, so its number is not free.
    Open { _file: Arc<File> },
    /// When the file was made, where the disk says. Not when it was changed: a rename or a hard
    /// link sets that.
    Born(Option<SystemTime>),
}

/// So many sources are held open. A process may have 1024 files open, on macOS 256.
const HELD: usize = 128;

/// `path` held open, without waiting for the writer of a pipe and without the right to read.
#[cfg(any(target_os = "linux", target_os = "android"))]
fn hold(path: &Path) -> Option<File> {
    use std::os::unix::fs::OpenOptionsExt as _;
    let mut how = OpenOptions::new();
    how.read(true).custom_flags(libc::O_PATH);
    how.open(path).ok()
}

/// `path` held open. A pipe is not: its writer would take this for its reader.
#[cfg(all(unix, not(any(target_os = "linux", target_os = "android"))))]
fn hold(path: &Path) -> Option<File> {
    use std::os::unix::fs::OpenOptionsExt as _;
    if !std::fs::metadata(path).is_ok_and(|m| m.is_file()) {
        return None;
    }
    let mut how = OpenOptions::new();
    how.read(true).custom_flags(libc::O_NONBLOCK);
    how.open(path).ok()
}

#[cfg(not(unix))]
fn hold(_: &Path) -> Option<File> {
    None
}

/// The device and the number of a file on it.
#[cfg(unix)]
fn disk(meta: &Metadata) -> Option<(u64, u64)> {
    use std::os::unix::fs::MetadataExt as _;
    Some((meta.dev(), meta.ino()))
}

#[cfg(not(unix))]
fn disk(_: &Metadata) -> Option<(u64, u64)> {
    None
}

/// The name of `path` in its folder, the folder resolved and the name itself not followed.
fn entry(path: &Path) -> PathBuf {
    let folder = (path.parent()).filter(|folder| !folder.as_os_str().is_empty());
    match path.file_name() {
        Some(name) => canonicalize_existing_prefix(folder.unwrap_or(Path::new("."))).join(name),
        None => canonicalize_existing_prefix(path),
    }
}

/// Whether bytes written into `file` get into what a rename puts at `target`, or into the file that
/// is there now: also through a link to a file that is not there yet.
pub(crate) fn leads_to(file: &Path, target: &Path) -> bool {
    let target_at = entry(target);
    let mut at = entry(file);
    // (As many links as Linux follows.)
    for _ in 0..40 {
        if at == target_at {
            return true;
        }
        let Ok(to) = std::fs::read_link(&at) else {
            break;
        };
        at = entry(&at.parent().unwrap_or(Path::new("/")).join(to));
    }
    let real = |path: &Path| std::fs::canonicalize(path).ok();
    let number = |path: &Path| std::fs::metadata(path).ok().as_ref().and_then(disk);
    real(file).is_some_and(|it| real(target) == Some(it))
        || number(file).is_some_and(|it| number(target) == Some(it))
}

impl Inputs {
    /// Those of `compiled`, the compile of `design`.
    pub(crate) fn of(design: &Path, compiled: &CompileResult) -> Self {
        let project = compiled.project.iter();
        let project = project.flat_map(|p| [p.path.clone(), p.registry_path.clone()]);
        let files = compiled.module_paths.iter().cloned().chain(project);
        Self::new(design, files, &compiled.asset_paths)
    }

    /// `design`, the `files` read for it and the `assets` it imports. The project file and the
    /// printer calibration that govern `design` are added.
    pub(crate) fn new(
        design: &Path,
        files: impl IntoIterator<Item = PathBuf>,
        assets: &[AssetPath],
    ) -> Self {
        let mut all = vec![design.to_path_buf()];
        all.extend(files);
        all.extend(datum_core::naming::find_project(design));
        all.extend(datum_core::calibration::discover::find_file(design));
        all.extend(assets.iter().map(|a| a.written.clone()));
        let assets = assets.iter().map(|a| a.file.clone());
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

        let mut inputs = Inputs::default();
        for file in all {
            for on_the_way in file.ancestors().filter(|p| !p.as_os_str().is_empty()) {
                if std::fs::symlink_metadata(on_the_way).is_ok_and(|m| m.is_symlink()) {
                    inputs.links.insert(entry(on_the_way));
                }
            }
            let held = (inputs.files.len() < HELD).then(|| hold(&file)).flatten();
            let meta = match &held {
                Some(held) => held.metadata(),
                None => std::fs::metadata(&file),
            };
            if let (Ok(path), Ok(meta)) = (std::fs::canonicalize(&file), meta) {
                let kept = match held {
                    Some(held) => Kept::Open {
                        _file: Arc::new(held),
                    },
                    None => Kept::Born(meta.created().ok()),
                };
                let disk = disk(&meta);
                inputs.files.push(Input { path, disk, kept });
            }
        }
        inputs
    }

    /// Whether `meta` is of one of the files: as it was read, or as its path leads now.
    fn holds(&self, meta: &Metadata) -> bool {
        let Some(it) = disk(meta) else {
            return false;
        };
        (self.files.iter()).any(|input| {
            let as_read = input.disk == Some(it)
                && match input.kept {
                    Kept::Open { .. } | Kept::Born(None) => true,
                    Kept::Born(born) => born == meta.created().ok(),
                };
            as_read
                || std::fs::metadata(&input.path).is_ok_and(|now| disk(&now) == Some(it))
        })
    }

    /// Whether writing or replacing `target` would harm one of the files.
    pub(crate) fn hit(&self, target: &Path) -> bool {
        if self.links.contains(&entry(target)) {
            return true;
        }
        let at = canonicalize_existing_prefix(target);
        std::fs::metadata(&at).is_ok_and(|meta| {
            !meta.is_dir() && (self.files.iter().any(|i| i.path == at) || self.holds(&meta))
        })
    }

    /// Whether what a rename has just moved from `target` to `aside` is one of the files.
    pub(crate) fn moved(&self, target: &Path, aside: &Path) -> bool {
        let was = entry(target);
        if self.links.contains(&was) || self.files.iter().any(|i| i.path == was) {
            return true;
        }
        match std::fs::read_link(aside) {
            // A link leads on from where it was.
            Ok(to) => std::fs::metadata(was.parent().unwrap_or(Path::new("/")).join(to))
                .is_ok_and(|meta| self.holds(&meta)),
            Err(_) => std::fs::symlink_metadata(aside).is_ok_and(|meta| self.holds(&meta)),
        }
    }
}

/// The E0510 reason for `hit`, as the caller spells them, saying to name another `instead`
/// (`file`, `folder`).
pub(crate) fn refusal(hit: &[&Path], instead: &str) -> String {
    let names: Vec<String> = hit.iter().map(|p| format!("`{}`", p.display())).collect();
    let (is, it) = if hit.len() == 1 {
        ("is", "it")
    } else {
        ("are", "them")
    };
    format!(
        "{} {is} read by the design: move {it} away or name another {instead}",
        names.join(", ")
    )
}

/// For all `targets` of a command at once, before the first is written or removed, and as late as
/// that can be done. `Err` is the E0510 reason and names every one that is hit. A folder, a pipe or
/// a device in the place of a target is left to the writer.
pub(crate) fn keep(inputs: &Inputs, targets: &[PathBuf], instead: &str) -> Result<(), String> {
    let hit: Vec<&Path> = (targets.iter())
        .map(PathBuf::as_path)
        .filter(|target| inputs.hit(target))
        .collect();
    match hit.is_empty() {
        true => Ok(()),
        false => Err(refusal(&hit, instead)),
    }
}

/// Why [`write`] wrote nothing, or not all.
#[derive(Debug)]
pub(crate) enum NotWritten {
    /// The E0510 reason: nothing was written.
    Source(String),
    Failed(PathBuf, std::io::Error),
}

/// Put the bytes of each of `files` into its path, as [`std::fs::write`] does: an existing file
/// stays the same file with its mode, a link is followed, a pipe or a device takes the bytes.
///
/// Every file is opened without being emptied, and what was opened is compared with `inputs`
/// before the first is changed.
pub(crate) fn write(
    inputs: &Inputs,
    files: &[(PathBuf, &[u8])],
    instead: &str,
) -> Result<(), NotWritten> {
    let targets: Vec<PathBuf> = files.iter().map(|(path, _)| path.clone()).collect();
    keep(inputs, &targets, instead).map_err(NotWritten::Source)?;
    // The files that are new here, to take away again when nothing is to be written.
    let mut made: Vec<PathBuf> = Vec::new();
    let remove = |made: &[PathBuf]| {
        for path in made {
            let _ = std::fs::remove_file(path);
        }
    };
    let mut open: Vec<Option<File>> = Vec::new();
    let mut hit: Vec<&Path> = Vec::new();
    for (path, _) in files {
        // A pipe is opened when its bytes are there: its reader may wait for the file before it.
        if std::fs::metadata(path).is_ok_and(|m| !m.is_file() && !m.is_dir()) {
            open.push(None);
            continue;
        }
        match open_kept(path) {
            Ok((file, new)) => {
                let meta = file.metadata();
                if meta.is_ok_and(|m| inputs.holds(&m)) {
                    hit.push(path);
                } else if new {
                    made.push(canonicalize_existing_prefix(path));
                }
                open.push(Some(file));
            }
            Err(e) => {
                remove(&made);
                return Err(NotWritten::Failed(path.clone(), e));
            }
        }
    }
    if !hit.is_empty() {
        remove(&made);
        return Err(NotWritten::Source(refusal(&hit, instead)));
    }
    for ((path, bytes), file) in files.iter().zip(open) {
        let put = || -> std::io::Result<()> {
            let mut file = match file {
                Some(file) => file,
                None => OpenOptions::new().write(true).open(path)?,
            };
            if file.metadata()?.is_file() {
                file.set_len(0)?;
            }
            file.write_all(bytes)
        };
        put().map_err(|e| NotWritten::Failed(path.clone(), e))?;
    }
    Ok(())
}

/// `path` open for writing with its bytes still in it, and whether it is new.
fn open_kept(path: &Path) -> std::io::Result<(File, bool)> {
    match OpenOptions::new().write(true).create_new(true).open(path) {
        Ok(file) => Ok((file, true)),
        Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
            // A link to nowhere is followed, as `std::fs::write` does.
            let new = std::fs::metadata(path).is_err();
            let mut keep = OpenOptions::new();
            keep.write(true).create(true).truncate(false);
            Ok((keep.open(path)?, new))
        }
        Err(e) => Err(e),
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    /// A design, and another name of it that turns up after the targets were looked at.
    fn design() -> (tempfile::TempDir, PathBuf, Inputs) {
        let dir = tempfile::tempdir().unwrap();
        let design = dir.path().join("d.datum");
        std::fs::write(&design, "the user's").unwrap();
        let inputs = Inputs::new(&design, [], &[]);
        (dir, design, inputs)
    }

    /// An editor that saves by a rename leaves what was read under its old number only.
    #[test]
    fn a_source_is_kept_under_the_number_it_was_read_as() {
        let (dir, design, inputs) = design();
        let other = dir.path().join("other.stl");
        std::fs::hard_link(&design, &other).unwrap();
        std::fs::write(dir.path().join("new"), "saved again").unwrap();
        std::fs::rename(dir.path().join("new"), &design).unwrap();
        let why = write(&inputs, &[(other.clone(), b"picture")], "file").unwrap_err();
        assert!(matches!(why, NotWritten::Source(_)), "{why:?}");
        assert_eq!(std::fs::read(other).unwrap(), b"the user's");
    }

    #[test]
    fn a_number_given_to_a_later_file_does_not_make_it_a_source() {
        let (dir, design, mut inputs) = design();
        let later = dir.path().join("bodies.json");
        std::fs::write(&later, "of this run").unwrap();
        std::fs::remove_file(design).unwrap();
        // Not held, as past [`HELD`] or where it cannot be opened, and born before `later`.
        inputs.files[0].disk = disk(&std::fs::metadata(&later).unwrap());
        inputs.files[0].kept = Kept::Born(Some(SystemTime::UNIX_EPOCH));
        assert!(!inputs.hit(&later));
    }

    #[test]
    fn a_source_that_is_not_held_is_kept_under_its_number() {
        let (dir, design, _) = design();
        let at = |i: usize| dir.path().join(format!("{i}.datum"));
        for i in 0..HELD {
            std::fs::write(at(i), "a module").unwrap();
        }
        let inputs = Inputs::new(&design, (0..HELD).map(at), &[]);
        let (last, other) = (at(HELD - 1), dir.path().join("other.stl"));
        std::fs::hard_link(&last, &other).unwrap();
        std::fs::write(dir.path().join("new"), "saved again").unwrap();
        std::fs::rename(dir.path().join("new"), last).unwrap();
        assert!(inputs.hit(&other));
    }

    /// Says nothing on a disk that never gives a freed number again.
    #[test]
    fn a_new_file_after_a_source_was_replaced_is_written() {
        let (dir, design, inputs) = design();
        std::fs::write(dir.path().join("new"), "saved again").unwrap();
        std::fs::rename(dir.path().join("new"), design).unwrap();
        let files: Vec<(PathBuf, &[u8])> = (0..16)
            .map(|i| (dir.path().join(i.to_string()), &b"made"[..]))
            .collect();
        write(&inputs, &files, "file").unwrap();
    }

    // Value: protects=a file that is written after others were put in place does not get into one of
    // them; fails_when=a link to a file that is still to come, or a second name of one that is there,
    // is not seen; seam=none.
    #[test]
    fn a_link_leads_to_a_file_that_is_still_to_come() {
        let dir = tempfile::tempdir().unwrap();
        let at = |name: &str| dir.path().join(name);
        std::fs::create_dir(at("out")).unwrap();
        let link = |to: &str, name: &str| std::os::unix::fs::symlink(to, at(name)).unwrap();
        link("out/tray.stl", "one.step");
        link("one.step", "two.step");
        link("round.step", "round.step");
        let leads = |from: &str| leads_to(&at(from), &at("out/tray.stl"));
        let told = |want: [bool; 5]| {
            let from = [
                "one.step",
                "two.step",
                "out/../out/tray.stl",
                "round.step",
                "other.step",
            ];
            assert_eq!(from.map(leads), want);
        };
        told([true, true, true, false, false]);
        std::fs::write(at("out/tray.stl"), "a body").unwrap();
        std::fs::hard_link(at("out/tray.stl"), at("other.step")).unwrap();
        told([true, true, true, false, true]);
    }

    #[test]
    fn what_was_moved_aside_is_looked_at() {
        let (dir, design, inputs) = design();
        let target = dir.path().join("tray.stl");
        let aside = dir.path().join("aside");
        for link in [false, true] {
            if link {
                std::os::unix::fs::symlink("d.datum", &target).unwrap();
            } else {
                std::fs::hard_link(&design, &target).unwrap();
            }
            std::fs::rename(&target, &aside).unwrap();
            assert!(inputs.moved(&target, &aside), "link: {link}");
            std::fs::remove_file(&aside).unwrap();
        }
        std::fs::write(&aside, "an earlier export").unwrap();
        assert!(!inputs.moved(&target, &aside));
    }
}
