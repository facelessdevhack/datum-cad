//! The files of an export: staged in a folder of their own, then moved into place all at once, so that
//! nothing is half-written. Every writer of per-part files does it this way.

use std::path::{Path, PathBuf};

/// The files that no export writes over or removes: those the design was made from. `()` knows none.
pub trait KeptFiles {
    /// `Err`: the reason, when one of `touched` would harm one of them.
    fn keep(&self, touched: &[PathBuf]) -> Result<(), String>;
    /// Whether what a rename has just moved from `target` to `aside` is one of them.
    fn moved(&self, target: &Path, aside: &Path) -> bool;
    /// The reason for having found `target` to be one.
    fn refusal(&self, target: &Path) -> String;
}

impl KeptFiles for () {
    fn keep(&self, _: &[PathBuf]) -> Result<(), String> {
        Ok(())
    }

    fn moved(&self, _: &Path, _: &Path) -> bool {
        false
    }

    fn refusal(&self, target: &Path) -> String {
        format!("`{}` is read by the design", target.display())
    }
}

/// The paths of one part's two files in `dir`.
pub fn part_paths(dir: &Path, stem: &str) -> (PathBuf, PathBuf) {
    (
        dir.join(format!("{stem}.step")),
        dir.join(format!("{stem}.stl")),
    )
}

/// The E0508 text for an export folder that cannot be made.
pub fn cannot_make(dir: &Path, why: &std::io::Error) -> String {
    format!(
        "[E0508] Error: cannot create the export directory `{}`: {why}",
        dir.display()
    )
}

/// `write` into the folder `dir`, which is made if missing (`not_made` if it cannot be) and, where this call
/// made it, removed again after a failure that left it empty.
pub fn in_export_dir<T, E>(
    dir: &Path,
    not_made: impl FnOnce(std::io::Error) -> E,
    write: impl FnOnce() -> Result<T, E>,
) -> Result<T, E> {
    let created = !dir.exists();
    std::fs::create_dir_all(dir).map_err(not_made)?;
    let result = write();
    if result.is_err() && created {
        // Only succeeds when the directory is empty again — never removes user files.
        let _ = std::fs::remove_dir(dir);
    }
    result
}

/// `DATUM_EXPORT_PROFILE=1`: print how long each export step took (stderr; a diagnostic
/// knob, never part of the deterministic output).
pub fn export_profile(what: &str, t0: std::time::Instant) {
    if std::env::var("DATUM_EXPORT_PROFILE").is_ok_and(|v| v == "1") {
        eprintln!(
            "[export-profile] {what}: {:.3}s",
            t0.elapsed().as_secs_f64()
        );
    }
}

/// A fresh, uniquely named staging directory inside an export directory (same file system):
/// files are written under their FINAL names into `new_dir`, then [`Staging::commit`] moves
/// them all into place at once ([`commit_staged`]). Removed on drop, unless a rollback could
/// not put a user's file back — then it is kept and named.
pub struct Staging<'a> {
    dir: PathBuf,
    /// What no commit writes over or removes.
    inputs: &'a dyn KeptFiles,
    staging: tempfile::TempDir,
    /// Where the files are staged.
    pub new_dir: PathBuf,
    old_dir: PathBuf,
}

impl<'a> Staging<'a> {
    /// A staging directory in `dir` (which must exist). `Err`: the E0510 reason.
    pub fn new(dir: &Path, inputs: &'a dyn KeptFiles) -> Result<Self, String> {
        let staging = tempfile::Builder::new()
            .prefix(".datum-export-")
            .tempdir_in(dir)
            .map_err(|e| {
                format!(
                    "could not create a staging directory in `{}`: {e}",
                    dir.display()
                )
            })?;
        let new_dir = staging.path().join("new");
        let old_dir = staging.path().join("old");
        for d in [&new_dir, &old_dir] {
            std::fs::create_dir(d)
                .map_err(|e| format!("could not create `{}`: {e}", d.display()))?;
        }
        Ok(Staging {
            dir: dir.to_path_buf(),
            inputs,
            staging,
            new_dir,
            old_dir,
        })
    }

    /// Move every staged file onto its target in `dir` (one per target, by file name) in one
    /// transaction. `Err`: the E0510 reason (nothing from the export kept; the previous files
    /// unchanged or, should a restore fail, kept in the staging directory, which is named).
    pub fn commit(self, targets: &[PathBuf]) -> Result<(), String> {
        self.commit_removing(targets, &[])
    }

    /// [`Self::commit`] that also REMOVES the files `removed` (stale files of an earlier
    /// export the new set does not contain) in the same transaction: a failure puts them
    /// back with the replaced ones.
    pub fn commit_removing(self, targets: &[PathBuf], removed: &[PathBuf]) -> Result<(), String> {
        let untouched = || format!("nothing was written to `{}`", self.dir.display());
        let touched: Vec<PathBuf> = targets.iter().chain(removed).cloned().collect();
        (self.inputs.keep(&touched)).map_err(|why| format!("{why} — {}", untouched()))?;
        let source = |target: &Path, aside: &Path| self.inputs.moved(target, aside);
        match commit_staged(&self.new_dir, &self.old_dir, (targets, removed), &source) {
            Err(CommitError::Source(path)) => {
                Err(format!("{} — {}", self.inputs.refusal(&path), untouched()))
            }
            Ok(()) => Ok(()),
            Err(CommitError::Refused(why)) => Err(format!("{why} — {}", untouched())),
            Err(CommitError::RolledBack(why)) => Err(format!(
                "{why} — rolled back: nothing from this export was kept and the previous files \
                 in `{}` are unchanged",
                self.dir.display()
            )),
            Err(CommitError::RestoreFailed(why)) => {
                // Keep the staging directory: it holds the user's original files.
                let kept = self.staging.keep();
                Err(format!(
                    "{why} — and some of the previous files could not be put back; they are \
                     kept in `{}`",
                    kept.join("old").display()
                ))
            }
        }
    }
}

/// Why [`commit_staged`] did not complete.
#[derive(Debug, PartialEq)]
enum CommitError {
    /// The preflight refused a target: nothing was touched.
    Refused(String),
    /// A move failed and everything was rolled back.
    RolledBack(String),
    /// What was moved aside is a file of the design: everything was moved back.
    Source(PathBuf),
    /// A move failed AND a replaced file could not be put back (it stays in `old_dir`).
    RestoreFailed(String),
}

/// Move the staged files (`new_dir/<name>`, one per target) onto their `targets`, and
/// remove the files `removed` (none of them a target).
///
/// Preflight first: every target must be absent or a plain file / symlink, every removed
/// path a plain file / symlink — anything else (a directory in the way) refuses BEFORE
/// anything is touched. Then every existing target and every removed file is moved aside
/// into `old_dir`, and the staged files are renamed into place. If `source` knows what was
/// moved, or any move fails, the
/// files already placed are removed and every moved-aside file is renamed back, so the
/// user's previous files are never lost.
fn commit_staged(
    new_dir: &Path,
    old_dir: &Path,
    (targets, removed): (&[PathBuf], &[PathBuf]),
    source: &dyn Fn(&Path, &Path) -> bool,
) -> Result<(), CommitError> {
    for gone in removed {
        match std::fs::symlink_metadata(gone) {
            Ok(m) if m.is_file() || m.file_type().is_symlink() => {}
            _ => {
                return Err(CommitError::Refused(format!(
                    "`{}` (a file of an earlier export) is not a plain file",
                    gone.display()
                )))
            }
        }
    }
    for target in targets {
        match std::fs::symlink_metadata(target) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Ok(m) if m.is_file() || m.file_type().is_symlink() => {}
            Ok(_) => {
                return Err(CommitError::Refused(format!(
                    "`{}` exists and is not a plain file",
                    target.display()
                )))
            }
            Err(e) => {
                return Err(CommitError::Refused(format!(
                    "cannot inspect `{}`: {e}",
                    target.display()
                )))
            }
        }
    }
    let name_of = |t: &Path| t.file_name().map(PathBuf::from).unwrap_or_default();
    let mut aside: Vec<(PathBuf, PathBuf)> = Vec::new();
    let mut placed: Vec<PathBuf> = Vec::new();
    let mut failure: Option<String> = None;
    let mut taken: Option<PathBuf> = None;
    for target in targets.iter().chain(removed) {
        if std::fs::symlink_metadata(target).is_ok() {
            let backup = old_dir.join(name_of(target));
            if let Err(e) = std::fs::rename(target, &backup) {
                failure = Some(format!("could not move `{}` aside: {e}", target.display()));
                break;
            }
            aside.push((target.clone(), backup.clone()));
            if source(target, &backup) {
                taken = Some(target.clone());
                break;
            }
        }
    }
    if failure.is_none() && taken.is_none() {
        for target in targets {
            if let Err(e) = std::fs::rename(new_dir.join(name_of(target)), target) {
                failure = Some(format!(
                    "could not move `{}` into place: {e}",
                    target.display()
                ));
                break;
            }
            placed.push(target.clone());
        }
    }
    if failure.is_none() && taken.is_none() {
        return Ok(());
    }
    for path in &placed {
        let _ = std::fs::remove_file(path);
    }
    let mut restored = true;
    for (target, backup) in &aside {
        if std::fs::rename(backup, target).is_err() {
            restored = false;
        }
    }
    let why = failure.unwrap_or_else(|| "a file of the design was moved".to_string());
    Err(match taken {
        _ if !restored => CommitError::RestoreFailed(why),
        Some(path) => CommitError::Source(path),
        None => CommitError::RolledBack(why),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A scratch directory holding `files` (name, content); `dirs` are sub-directories.
    fn scratch(files: &[(&str, &str)], dirs: &[&str]) -> tempfile::TempDir {
        let t = tempfile::tempdir().expect("tempdir");
        for (name, body) in files {
            std::fs::write(t.path().join(name), body).expect("write");
        }
        for d in dirs {
            std::fs::create_dir_all(t.path().join(d)).expect("mkdir");
        }
        t
    }

    fn read(p: &Path) -> String {
        std::fs::read_to_string(p).unwrap_or_else(|e| format!("<{e}>"))
    }

    #[test]
    fn commit_replaces_existing_files_and_places_new_ones() {
        let dir = scratch(&[("a.step", "OLD")], &[]);
        let stage = scratch(&[("a.step", "NEW-A"), ("b.stl", "NEW-B")], &["old"]);
        let targets = [dir.path().join("a.step"), dir.path().join("b.stl")];
        assert_eq!(
            commit_staged(
                stage.path(),
                &stage.path().join("old"),
                (&targets, &[]),
                &|_, _| false
            ),
            Ok(())
        );
        assert_eq!(read(&targets[0]), "NEW-A");
        assert_eq!(read(&targets[1]), "NEW-B");
    }

    #[test]
    fn removed_files_go_with_the_commit_and_come_back_on_a_rollback() {
        let dir = scratch(&[("a.ts", "OLD-A"), ("a.data-02.ts", "STALE")], &[]);
        let stage = scratch(&[("a.ts", "NEW-A")], &["old"]);
        let targets = [dir.path().join("a.ts")];
        let removed = [dir.path().join("a.data-02.ts")];
        assert_eq!(
            commit_staged(
                stage.path(),
                &stage.path().join("old"),
                (&targets, &removed),
                &|_, _| false
            ),
            Ok(())
        );
        assert_eq!(read(&targets[0]), "NEW-A");
        assert!(!removed[0].exists());
        // A failed move puts the removed file back with the replaced one.
        let dir = scratch(&[("a.ts", "OLD-A"), ("a.data-02.ts", "STALE")], &[]);
        let stage = scratch(&[("a.ts", "NEW-A")], &["old"]);
        let targets = [dir.path().join("a.ts"), dir.path().join("b.ts")];
        let removed = [dir.path().join("a.data-02.ts")];
        let r = commit_staged(
            stage.path(),
            &stage.path().join("old"),
            (&targets, &removed),
            &|_, _| false,
        );
        assert!(matches!(r, Err(CommitError::RolledBack(_))), "{r:?}");
        assert_eq!(read(&targets[0]), "OLD-A");
        assert_eq!(read(&removed[0]), "STALE");
    }

    #[test]
    fn a_directory_in_the_way_is_refused_before_anything_is_touched() {
        // The review repro: earlier-run files + a DIRECTORY named like a target.
        let dir = scratch(
            &[("base.step", "OLD-STEP"), ("disc.stl", "OLD-STL")],
            &["pad.stl"],
        );
        let stage = scratch(
            &[("base.step", "N"), ("disc.stl", "N"), ("pad.stl", "N")],
            &["old"],
        );
        let targets = [
            dir.path().join("base.step"),
            dir.path().join("disc.stl"),
            dir.path().join("pad.stl"),
        ];
        let r = commit_staged(
            stage.path(),
            &stage.path().join("old"),
            (&targets, &[]),
            &|_, _| false,
        );
        assert!(matches!(r, Err(CommitError::Refused(_))), "{r:?}");
        assert_eq!(read(&targets[0]), "OLD-STEP");
        assert_eq!(read(&targets[1]), "OLD-STL");
        assert!(targets[2].is_dir());
    }

    #[test]
    fn a_failed_move_rolls_back_and_restores_the_previous_files() {
        // The preflight passes, then the second move fails (its staged file is missing):
        // the first placed file is removed and the moved-aside original put back.
        let dir = scratch(&[("a.step", "OLD-A"), ("b.stl", "OLD-B")], &[]);
        let stage = scratch(&[("a.step", "NEW-A")], &["old"]);
        let targets = [dir.path().join("a.step"), dir.path().join("b.stl")];
        let r = commit_staged(
            stage.path(),
            &stage.path().join("old"),
            (&targets, &[]),
            &|_, _| false,
        );
        assert!(matches!(r, Err(CommitError::RolledBack(_))), "{r:?}");
        assert_eq!(read(&targets[0]), "OLD-A");
        assert_eq!(read(&targets[1]), "OLD-B");
        // A target that did not exist before is not left behind.
        let fresh = scratch(&[], &[]);
        let stage = scratch(&[("a.step", "NEW-A")], &["old"]);
        let targets = [fresh.path().join("a.step"), fresh.path().join("b.stl")];
        let r = commit_staged(
            stage.path(),
            &stage.path().join("old"),
            (&targets, &[]),
            &|_, _| false,
        );
        assert!(matches!(r, Err(CommitError::RolledBack(_))), "{r:?}");
        assert!(!targets[0].exists() && !targets[1].exists());
    }

    #[test]
    fn a_source_that_was_moved_aside_is_put_back() {
        let dir = tempfile::tempdir().unwrap();
        let (new, old) = (dir.path().join("new"), dir.path().join("old"));
        for folder in [&new, &old] {
            std::fs::create_dir(folder).unwrap();
        }
        let targets = [dir.path().join("a.stl"), dir.path().join("b.stl")];
        for (target, staged) in targets.iter().zip(["a.stl", "b.stl"]) {
            std::fs::write(target, "there before").unwrap();
            std::fs::write(new.join(staged), "new").unwrap();
        }
        let second = |target: &Path, _: &Path| target == targets[1];
        let r = commit_staged(&new, &old, (&targets, &[]), &second);
        assert_eq!(r, Err(CommitError::Source(targets[1].clone())));
        for target in &targets {
            assert_eq!(std::fs::read(target).unwrap(), b"there before");
        }
    }
}
