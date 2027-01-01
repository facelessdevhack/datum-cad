//! The one way a command, or a call from Python, writes a file of the user's: a file that the design
//! was made from stays as it is (E0510).
//!
//! A command takes [`Inputs`] once, right after its compile. Who keeps a design and writes later keeps
//! [`MadeFrom`] and takes them then. Who replaces a file by a rename asks [`keep`] right before; who puts
//! bytes into a file calls [`write`].

use std::collections::BTreeSet;
use std::fs::{File, Metadata, OpenOptions};
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::ast::Program;
use crate::diag::{Diagnostic, SourceMap};
use crate::imported_files::follow;
use crate::ir::Design;
use crate::module::{canonicalize_existing_prefix, AssetPath};
use crate::naming::{find_project, load_project, parse_project, registry_path, LoadedProject};
use crate::pipeline::CompileResult;

/// The files that this run made its design from, as they were when it had read them.
#[derive(Clone, Debug, Default)]
pub struct Inputs {
    files: Vec<Input>,
    /// The symbolic links on the way to them, the files' own names included.
    links: BTreeSet<PathBuf>,
}

#[derive(Clone, Debug)]
struct Input {
    /// Canonical.
    path: PathBuf,
    disk: Option<(u64, u64)>,
    /// Open, so that the disk cannot give the number to a later file. `None` past
    /// [`held_at_most`], or where it cannot be opened: then the number alone tells.
    _held: Option<Arc<File>>,
}

/// So many sources are held open at most.
const HELD: usize = 128;

/// A quarter of `open_files`, the files a process may have open at once: the rest is for the
/// command itself.
#[cfg(unix)]
fn share(open_files: libc::rlim_t) -> usize {
    usize::try_from(open_files / 4).map_or(HELD, |quarter| quarter.min(HELD))
}

#[cfg(unix)]
fn held_at_most() -> usize {
    let mut limit = libc::rlimit {
        rlim_cur: 0,
        rlim_max: 0,
    };
    // SAFETY: the call writes into `limit` only.
    let told = unsafe { libc::getrlimit(libc::RLIMIT_NOFILE, &mut limit) } == 0;
    share(if told { limit.rlim_cur } else { 0 })
}

#[cfg(not(unix))]
fn held_at_most() -> usize {
    0
}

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
pub fn leads_to(file: &Path, target: &Path) -> bool {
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
    pub fn of(design: &Path, compiled: &CompileResult) -> Self {
        let files = compiled.module_paths.iter().cloned();
        Self::new(design, files, &compiled.asset_paths)
    }

    /// `design`, the `files` read for it and the `assets` it imports. The project file with its name
    /// registry and the printer calibration that govern `design` are added.
    pub fn new(
        design: &Path,
        files: impl IntoIterator<Item = PathBuf>,
        assets: &[AssetPath],
    ) -> Self {
        let mut all = vec![design.to_path_buf()];
        all.extend(files);
        if let Some(project) = find_project(design) {
            let text = std::fs::read_to_string(&project).unwrap_or_default();
            all.push(registry_path(&project, parse_project(&text, 0).0.as_ref()));
            all.push(project);
        }
        all.extend(crate::calibration::discover::find_file(design));
        Self::those(all, assets)
    }

    /// `files` and `assets`, with whatever the kernel reads along with a STEP of these.
    fn those(files: Vec<PathBuf>, assets: &[AssetPath]) -> Self {
        let mut all = files;
        all.extend(assets.iter().map(|a| a.written.clone()));
        let assets = assets.iter().map(|a| a.file.clone());
        let (step, other): (Vec<_>, Vec<_>) = assets.partition(|file| {
            let ext = file.extension().and_then(|e| e.to_str()).unwrap_or("");
            ext.eq_ignore_ascii_case("step") || ext.eq_ignore_ascii_case("stp")
        });
        all.extend(follow(step, |_| ()).into_iter().map(|file| file.path));
        all.extend(other);

        let mut inputs = Inputs::default();
        let most = held_at_most();
        for file in all {
            for on_the_way in file.ancestors().filter(|p| !p.as_os_str().is_empty()) {
                if std::fs::symlink_metadata(on_the_way).is_ok_and(|m| m.is_symlink()) {
                    inputs.links.insert(entry(on_the_way));
                }
            }
            let held = (inputs.files.len() < most).then(|| hold(&file)).flatten();
            let meta = match &held {
                Some(held) => held.metadata(),
                None => std::fs::metadata(&file),
            };
            if let (Ok(path), Ok(meta)) = (std::fs::canonicalize(&file), meta) {
                let disk = disk(&meta);
                let _held = held.map(Arc::new);
                inputs.files.push(Input { path, disk, _held });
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
            input.disk == Some(it)
                || std::fs::metadata(&input.path).is_ok_and(|now| disk(&now) == Some(it))
        })
    }

    /// Whether writing or replacing `target` would harm one of the files.
    pub fn hit(&self, target: &Path) -> bool {
        if self.links.contains(&entry(target)) {
            return true;
        }
        let at = canonicalize_existing_prefix(target);
        std::fs::metadata(&at).is_ok_and(|meta| {
            !meta.is_dir() && (self.files.iter().any(|i| i.path == at) || self.holds(&meta))
        })
    }

    /// Whether what a rename has just moved from `target` to `aside` is one of the files.
    pub fn moved(&self, target: &Path, aside: &Path) -> bool {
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

/// What a design was made from, for who keeps the design and writes later. The paths are absolute: they
/// lead to the same files from another working folder.
#[derive(Clone, Debug, Default)]
pub struct MadeFrom {
    /// The `.datum` file or the folder it was loaded from.
    entry: Option<PathBuf>,
    files: Vec<PathBuf>,
    assets: Vec<AssetPath>,
    program: Arc<Program>,
    /// The folder that the paths of its source map start from.
    folder: PathBuf,
}

impl MadeFrom {
    /// The design at `entry`, with the `files` that were read for it, the `assets` it imports and its
    /// `program`.
    pub fn entry(
        entry: &Path,
        files: &[PathBuf],
        assets: &[AssetPath],
        program: Arc<Program>,
    ) -> Self {
        let assets = assets.iter().map(|asset| AssetPath {
            written: absolute(&asset.written),
            file: absolute(&asset.file),
        });
        MadeFrom {
            entry: Some(absolute(entry)),
            assets: assets.collect(),
            program,
            folder: absolute(Path::new(".")),
            ..Self::files(files.iter().cloned())
        }
    }

    /// Files of which none is a `.datum` design.
    pub fn files(files: impl IntoIterator<Item = PathBuf>) -> Self {
        MadeFrom {
            files: files.into_iter().map(|file| absolute(&file)).collect(),
            ..Self::default()
        }
    }

    /// Empty for a design that no `.datum` file was loaded for.
    pub fn program(&self) -> &Program {
        &self.program
    }

    /// The project that governs the design, as it is now, and what is wrong with it
    /// ([`load_project`]). `map`, that of the design, gets its files.
    pub fn project(&self, map: &mut SourceMap) -> Option<(LoadedProject, Vec<Diagnostic>)> {
        let entry = self.entry.as_ref()?;
        let shown: Vec<String> = map.files.iter().map(|file| file.path.clone()).collect();
        for file in &mut map.files {
            if let Some(path) = file.disk_path() {
                file.path = self.folder.join(path).display().to_string();
            }
        }
        let project = load_project(entry, &mut map.text, &mut map.files);
        for (file, shown) in map.files.iter_mut().zip(shown) {
            file.path = shown;
        }
        project
    }

    /// Those files as they are now, with what `design` imports.
    pub fn inputs(&self, design: &Design) -> Inputs {
        let imported = design.imported_assets.iter().map(|asset| AssetPath {
            written: PathBuf::from(&asset.path),
            file: PathBuf::from(&asset.path),
        });
        let known = |file: &Path| self.assets.iter().any(|asset| asset.file == file);
        let others = imported.filter(|asset| !known(&asset.file));
        let assets: Vec<AssetPath> = self.assets.iter().cloned().chain(others).collect();
        let files = self.files.iter().cloned();
        match &self.entry {
            Some(entry) => Inputs::new(entry, files, &assets),
            None => Inputs::those(files.collect(), &assets),
        }
    }
}

fn absolute(path: &Path) -> PathBuf {
    std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf())
}

/// The E0510 reason for `hit`, as the caller spells them, saying to name another `instead`
/// (`file`, `folder`).
pub fn refusal(hit: &[&Path], instead: &str) -> String {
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
pub fn keep(inputs: &Inputs, targets: &[PathBuf], instead: &str) -> Result<(), String> {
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
pub enum NotWritten {
    /// The E0510 reason: nothing was written.
    Source(String),
    Failed(PathBuf, std::io::Error),
}

/// Put the bytes of each of `files` into its path, as [`std::fs::write`] does: an existing file
/// stays the same file with its mode, a link is followed, a pipe or a device takes the bytes.
///
/// Every file is opened without being emptied, and what was opened is compared with `inputs`
/// before the first is changed.
pub fn write(inputs: &Inputs, files: &[(PathBuf, &[u8])], instead: &str) -> Result<(), NotWritten> {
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
    fn a_removed_source_keeps_its_number_to_itself() {
        use std::os::unix::fs::MetadataExt as _;
        let (_dir, design, inputs) = design();
        std::fs::remove_file(design).unwrap();
        let held = inputs.files[0]._held.as_ref().unwrap().metadata().unwrap();
        assert_eq!((held.nlink(), disk(&held)), (0, inputs.files[0].disk));
    }

    /// A design that is kept: what it was loaded from, what governs it, and what its imports lead to.
    #[test]
    fn the_files_of_a_kept_design_are_known_later() {
        let dir = tempfile::tempdir().unwrap();
        let at = |name: &str| dir.path().join(name);
        let import = "import_geometry tray \"tray.stl\";\npub fn one() -> Solid { return tray; }\n";
        std::fs::write(at("d.datum"), import).unwrap();
        for name in ["store.stl", "datum.toml", "datum-names.toml"] {
            std::fs::write(at(name), "").unwrap();
        }
        std::os::unix::fs::symlink("store.stl", at("tray.stl")).unwrap();
        let module = crate::pipeline::LoadedModule::from_path(&at("d.datum"));
        let inputs = module.made_from.inputs(&Design::default());
        for (name, hit) in [
            ("d.datum", true),
            ("store.stl", true),
            ("tray.stl", true),
            ("datum.toml", true),
            ("datum-names.toml", true),
            ("other.stl", false),
        ] {
            assert_eq!(inputs.hit(&at(name)), hit, "{name}");
        }
        // One that no file was loaded for has what the design itself imports.
        let mut design = Design::default();
        design.imported_assets.push(crate::ir::ImportedAsset {
            path: at("tray.stl").display().to_string(),
            format: crate::ir::AssetFormat::Stl,
            content_hash: None,
            root: None,
            span: crate::Span::new(0, 0),
        });
        let inputs = MadeFrom::default().inputs(&design);
        assert!(inputs.hit(&at("store.stl")) && inputs.hit(&at("tray.stl")));
        assert!(!inputs.hit(&at("d.datum")));
    }

    #[test]
    fn a_quarter_of_the_open_files_are_held_at_most() {
        let limits = [0, 64, 256, 1024, libc::RLIM_INFINITY];
        assert_eq!(limits.map(share), [0, 16, 64, 128, 128]);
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
