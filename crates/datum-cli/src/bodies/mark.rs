//! Which files `datum assembly` may write over. What tells an STL of `--bodies` from every other file is
//! a mark in its header, or in the first line where it is text: which design and body it is and what the
//! rest of the file is. Without that very mark a file is somebody else's: it is neither replaced nor
//! removed. (Two runs at the same time are not told apart.)

#[cfg(feature = "occt")]
use std::io::Read as _;
use std::path::{Path, PathBuf};

use datum_core::pipeline::CompileResult;

use crate::param_export::fnv;

/// The header of a binary STL.
#[cfg(feature = "occt")]
const HEADER: usize = 80;
#[cfg(feature = "occt")]
const TEXT: &str = "solid datum";

/// The design whose files are written.
#[derive(Clone, Debug, Default)]
pub(crate) struct Own {
    design: PathBuf,
    /// The files the design is made from, itself too.
    reads: Vec<PathBuf>,
}

/// A folder with files of this design.
pub(super) struct Folder<'a> {
    own: &'a Own,
    dir: &'a Path,
    /// The way from the folder to the design's file: two designs of one name are two, and a project
    /// that is moved as a whole stays the same.
    way: PathBuf,
}

/// Whether both lead to one file: through links, or as two names of it on the disk.
fn one_file(a: &Path, b: &Path) -> bool {
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt as _;
        let on_disk = |p: &Path| std::fs::metadata(p).ok().map(|m| (m.dev(), m.ino()));
        on_disk(a).is_some_and(|a| on_disk(b) == Some(a))
    }
    #[cfg(not(unix))]
    {
        let real = |p: &Path| p.canonicalize().ok();
        real(a).is_some_and(|a| real(b) == Some(a))
    }
}

/// Opens `path` itself, not what a link leads to, and does not wait for whoever may write into it.
fn open(path: &Path) -> std::io::Result<std::fs::File> {
    let mut how = std::fs::OpenOptions::new();
    how.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        how.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK);
    }
    #[cfg(not(unix))]
    if std::fs::symlink_metadata(path)?.is_symlink() {
        return Err(std::io::Error::other("a link"));
    }
    how.open(path)
}

impl Own {
    pub(crate) fn new(design: &Path, result: &CompileResult) -> Own {
        let files = result.files.iter().map(|f| PathBuf::from(&f.path));
        let assets = result.asset_paths.iter().map(|a| a.file.clone());
        let itself = std::iter::once(design.to_path_buf());
        Own {
            design: design.to_path_buf(),
            reads: itself.chain(files).chain(assets).collect(),
        }
    }

    fn is_read(&self, path: &Path) -> bool {
        self.reads.iter().any(|r| one_file(r, path))
    }

    /// Why `file` must not be written: it leads to one the design is made from, or to one of `bodies`.
    pub(crate) fn bars(&self, file: &Path, bodies: &[PathBuf]) -> Option<String> {
        let named = file.display();
        if self.is_read(file) {
            return Some(format!("`{named}` is read by the design"));
        }
        let body = bodies.iter().find(|b| one_file(b, file))?;
        Some(format!("`{named}` leads to `{}`", body.display()))
    }

    /// The files of this design in `dir`, a folder that exists. `Err`: it cannot be said where it is.
    pub(super) fn at<'a>(&'a self, dir: &'a Path) -> Result<Folder<'a>, String> {
        let real = |p: &Path| {
            let real = p.canonicalize();
            real.map_err(|e| format!("cannot tell where `{}` is: {e}", p.display()))
        };
        let (design, folder) = (real(&self.design)?, real(dir)?);
        let shared = (design.components().zip(folder.components()))
            .take_while(|(a, b)| a == b)
            .count();
        let up = folder.components().skip(shared).map(|_| "..".as_ref());
        let down = design.components().skip(shared).map(|c| c.as_os_str());
        Ok(Folder {
            own: self,
            dir,
            way: up.chain(down).collect(),
        })
    }
}

impl Folder<'_> {
    /// The mark of file `name` with this `rest`.
    fn mark(&self, name: &str, rest: &[u8]) -> String {
        let mut who = self.way.as_os_str().as_encoded_bytes().to_vec();
        who.push(0);
        who.extend(name.bytes());
        format!(" body {:016x} {:016x}", fnv(&who), fnv(rest))
    }

    /// `stl`, as the writer makes it or with a mark, with the mark that file `name` has here.
    #[cfg(feature = "occt")]
    pub(super) fn marked(&self, name: &str, mut stl: Vec<u8>) -> Vec<u8> {
        let (room, rest) = if stl.starts_with(TEXT.as_bytes()) {
            let end = stl.iter().position(|&b| b == b'\n').unwrap_or(stl.len());
            (TEXT.len()..end, end)
        } else if stl.starts_with(datum_occt::STL_HEADER) && stl.len() > HEADER {
            (datum_occt::STL_HEADER.len()..HEADER, HEADER)
        } else {
            return stl;
        };
        let mut told = self.mark(name, &stl[rest..]).into_bytes();
        if rest == HEADER {
            told.resize(room.len(), 0);
        }
        stl.splice(room, told);
        stl
    }

    /// Whether these are the very bytes that were written as file `name`.
    #[cfg(feature = "occt")]
    fn wrote(&self, name: &str, stl: &[u8]) -> bool {
        let marked = |of: &[u8]| {
            stl.strip_prefix(of)
                .is_some_and(|s| s.starts_with(b" body "))
        };
        let ours = marked(TEXT.as_bytes()) || marked(datum_occt::STL_HEADER);
        ours && self.marked(name, stl.to_vec()) == stl
    }

    /// Why the file `name` must stay as it is; `None` where there is none, or one that an earlier export
    /// of this design wrote and nobody changed since.
    #[cfg(feature = "occt")]
    pub(super) fn keeps(&self, name: &str) -> Option<String> {
        let path = self.dir.join(name);
        let kept = |why: &str| Some(format!("`{}` {why}", path.display()));
        if self.own.is_read(&path) {
            return kept("is read by the design");
        }
        let ours = match open(&path) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return None,
            Err(_) => false,
            Ok(mut file) => {
                let mut stl = Vec::new();
                file.metadata().is_ok_and(|m| m.is_file())
                    && file.read_to_end(&mut stl).is_ok()
                    && self.wrote(name, &stl)
            }
        };
        if ours {
            return None;
        }
        kept("is not known to be an unchanged earlier export of this design's bodies")
    }
}

#[cfg(all(test, feature = "occt"))]
mod tests {
    use super::*;

    fn own(design: &Path) -> Own {
        Own {
            design: design.into(),
            reads: vec![design.into()],
        }
    }

    // Value: protects=a user's STL is never taken for ours: only this design's own mark for that very
    // body over the very bytes it was made for counts, in both forms of an STL; fails_when=a changed
    // byte, in the padding of the header too, another design's or body's file or an STL of
    // `datum export` passes.
    #[test]
    fn only_the_unchanged_file_of_this_design_is_ours() {
        let dir = tempfile::tempdir().expect("a directory");
        for design in ["a.datum", "b.datum"] {
            std::fs::write(dir.path().join(design), "").expect("write");
        }
        let [a, b] = ["a.datum", "b.datum"].map(|d| own(&dir.path().join(d)));
        let [a, b] = [&a, &b].map(|own| own.at(dir.path()).expect("a folder"));
        let mesh = |far: f64| datum_core::geom::TriMesh {
            positions: vec![[far, 0.0, 0.0], [far + 1.0, 0.0, 0.0], [far, 1.0, 0.0]],
            tris: vec![[0, 1, 2]],
        };
        // (Far out a corner is not kept in 32 bits: that one is text.)
        for (far, text) in [(0.0, false), (100_000_000.3, true)] {
            let (plain, fallback) = datum_occt::stl_bytes(&mesh(far), 0.05).expect("an STL");
            assert_eq!(fallback.is_some(), text);
            assert!(!a.wrote("x.stl", &plain));
            let marked = a.marked("x.stl", plain.clone());
            assert!(a.wrote("x.stl", &marked) && !b.wrote("x.stl", &marked));
            assert!(!a.wrote("y.stl", &marked));
            assert_eq!(a.marked("x.stl", plain), marked);
            if !text {
                assert_eq!(marked.len(), 84 + 50);
                assert_eq!(marked[80..84], 1u32.to_le_bytes());
            }
            for at in 0..marked.len() {
                let mut changed = marked.clone();
                changed[at] ^= 0x20;
                assert!(!a.wrote("x.stl", &changed), "byte {at}");
            }
            assert!(!a.wrote("x.stl", &marked[..marked.len() - 1]));
        }
    }

    // Value: protects=what is looked at is the file that was opened: a pipe with nobody at its other end,
    // a link and a folder are not ours, and the command goes on; fails_when=the check waits for a writer
    // that never comes.
    #[cfg(unix)]
    #[test]
    fn what_is_no_file_is_not_waited_for() {
        let dir = tempfile::tempdir().expect("a directory");
        let at = |p: &str| dir.path().join(p);
        std::fs::write(at("d.datum"), "").expect("write");
        let own = own(&at("d.datum"));
        let made = std::process::Command::new("mkfifo")
            .arg(at("pipe.stl"))
            .status();
        assert!(made.expect("mkfifo").success());
        std::os::unix::fs::symlink(at("nowhere"), at("link.stl")).expect("a link");
        std::fs::create_dir(at("folder.stl")).expect("a folder");
        let there = own.at(dir.path()).expect("a folder");
        for name in ["pipe.stl", "link.stl", "folder.stl"] {
            assert!(there.keeps(name).is_some(), "{name}");
        }
        assert!(there.keeps("nothing.stl").is_none());
        std::fs::hard_link(at("d.datum"), at("other.stl")).expect("a second name");
        let why = there.keeps("other.stl").expect("a reason");
        assert!(why.contains("read by the design"), "{why}");
    }

    // Value: protects=a design is known by its way from the folder, through a link too: another one of
    // the same name is another design; fails_when=a second run is refused its own files, or two designs
    // share a mark.
    #[test]
    fn a_design_is_known_by_its_way_from_the_folder() {
        let dir = tempfile::tempdir().expect("a directory");
        let at = |p: &str| dir.path().join(p);
        for p in ["one", "two", "out/stl"] {
            std::fs::create_dir_all(at(p)).expect("a folder");
        }
        for p in ["one", "two"] {
            std::fs::write(at(p).join("d.datum"), "").expect("write");
        }
        let way = |design: &str, out: &str| own(&at(design)).at(&at(out)).expect("a way").way;
        let first = way("one/d.datum", "out/stl");
        assert_eq!(first, Path::new("../../one/d.datum"));
        assert_eq!(way("one/../one/./d.datum", "out/stl"), first);
        assert_ne!(way("two/d.datum", "out/stl"), first);
        assert_eq!(way("one/d.datum", "one"), Path::new("d.datum"));
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(at("out"), at("link")).expect("a link");
            assert_eq!(way("one/d.datum", "link/stl"), first);
        }
    }
}
