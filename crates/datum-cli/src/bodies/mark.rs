//! What tells an STL of `--bodies` from every other file: a mark in its header, or in the first line
//! where it is text, with which design it is and what the rest of the file is. Without an unchanged
//! mark a file is somebody else's: it is neither replaced nor removed.

use std::path::Path;

use super::Own;
use crate::param_export::fnv;

/// The header of a binary STL.
const HEADER: usize = 80;
const TEXT: &str = "solid datum";

fn mark(design: &Path, rest: &[u8]) -> String {
    let design = design.as_os_str().as_encoded_bytes();
    format!("body {:016x} {:016x}", fnv(design), fnv(rest))
}

/// Where the mark of an STL as datum writes it goes, and where what it counts begins.
fn places(stl: &[u8]) -> Option<(std::ops::Range<usize>, usize)> {
    if stl.starts_with(TEXT.as_bytes()) {
        let end = stl.iter().position(|&b| b == b'\n')?;
        return Some((TEXT.len()..end, end));
    }
    (stl.starts_with(datum_occt::STL_HEADER) && stl.len() > HEADER)
        .then_some((datum_occt::STL_HEADER.len()..HEADER, HEADER))
}

impl Own {
    /// `stl`, fresh from the writer, with this design's mark.
    pub(crate) fn marked(&self, mut stl: Vec<u8>) -> Vec<u8> {
        let Some((room, rest)) = places(&stl) else {
            return stl;
        };
        let mut told = format!(" {}", mark(&self.design, &stl[rest..])).into_bytes();
        if rest == HEADER {
            told.resize(room.len(), 0);
        }
        stl.splice(room, told);
        stl
    }

    fn wrote(&self, stl: &[u8]) -> bool {
        places(stl).is_some_and(|(room, rest)| {
            let told = std::str::from_utf8(&stl[room]).unwrap_or("");
            told.trim_matches(['\0', ' ']) == mark(&self.design, &stl[rest..])
        })
    }

    /// Why the file `name` of `dir` must stay as it is; `None` where there is none, or one that an
    /// earlier export of this design wrote and nobody changed since.
    pub(crate) fn keeps(&self, dir: &Path, name: &str) -> Option<String> {
        let path = dir.join(name);
        let kept = |why: &str| Some(format!("`{}` {why}", path.display()));
        let kind = match std::fs::symlink_metadata(&path) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound || !dir.is_dir() => return None,
            Err(e) => return kept(&format!("cannot be looked at ({e})")),
            Ok(m) => m,
        };
        let real = std::fs::canonicalize(&path).ok();
        if real.is_some_and(|real| self.reads.contains(&real)) {
            return kept("is read by the design");
        }
        let ours = kind.is_file() && std::fs::read(&path).is_ok_and(|stl| self.wrote(&stl));
        if ours {
            return None;
        }
        kept("is not known to be an unchanged earlier export of this design's bodies")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a user's STL is never taken for ours: only this design's own mark over the very
    // bytes it was made for counts, in both forms of an STL; fails_when=a changed byte, another
    // design's file or an STL of `datum export` passes; why_new=the mark is new; seam=none.
    #[test]
    fn only_the_unchanged_file_of_this_design_is_ours() {
        let own = |design: &str| Own {
            design: design.into(),
            reads: Vec::new(),
        };
        let mesh = |far: f64| datum_core::geom::TriMesh {
            positions: vec![[far, 0.0, 0.0], [far + 1.0, 0.0, 0.0], [far, 1.0, 0.0]],
            tris: vec![[0, 1, 2]],
        };
        // (Far out a corner is not kept in 32 bits: that one is text.)
        for (far, text) in [(0.0, false), (100_000_000.3, true)] {
            let (plain, fallback) = datum_occt::stl_bytes(&mesh(far), 0.05).expect("an STL");
            assert_eq!(fallback.is_some(), text);
            assert!(!own("a.datum").wrote(&plain));
            let marked = own("a.datum").marked(plain.clone());
            assert!(own("a.datum").wrote(&marked) && !own("b.datum").wrote(&marked));
            assert_eq!(own("a.datum").marked(plain), marked);
            if !text {
                assert_eq!(marked.len(), 84 + 50);
                assert_eq!(marked[80..84], 1u32.to_le_bytes());
            }
            for at in (0..marked.len()).filter(|&at| marked[at] != 0) {
                let mut changed = marked.clone();
                changed[at] ^= 1;
                assert!(!own("a.datum").wrote(&changed), "byte {at}");
            }
            assert!(!own("a.datum").wrote(&marked[..marked.len() - 1]));
        }
    }
}
