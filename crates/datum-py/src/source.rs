//! Python source-file mapping to `datum_core::span::Span` and `SourceMap`.
//!
//! Each Python API call inspects the active CPython call stack (via `sys._getframe`)
//! to find the first user frame outside the `datum` wrapper package. The referenced
//! `.py` file is loaded once into a concatenated [`SourceMap`] (using `SourceFile`
//! entries, the exact representation `datum_core::module` uses), and the caller's
//! line is turned into a byte-offset [`Span`].
//!
//! That single mechanism gives Python designs:
//! - localized compiler / verification diagnostics pointing to the exact `.py` line, and
//! - face-origin provenance (`design.face_origins()`, `design.lookup(x, y, z)`) mapping
//!   built B-rep faces back through `ShapeId -> Shape.span -> file.py:line`.

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use datum_core::diag::{SourceFile, SourceMap};
use datum_core::span::Span;
use pyo3::prelude::*;

/// A captured Python source location.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PyLocation {
    pub file: String,
    pub line: usize,
    pub function: String,
}

/// Inspect the live Python call stack to locate the nearest user call site
/// outside the `datum` wrapper package. Returns `None` if no frame is available.
pub fn capture_py_location(py: Python<'_>) -> Option<PyLocation> {
    let sys = py.import("sys").ok()?;
    let getframe = sys.getattr("_getframe").ok()?;
    let mut frame = getframe.call0().ok()?;

    // Walk up the frame chain, skipping frames inside our own `datum` Python package
    // and frozen importlib/contextlib helpers.
    for _ in 0..64 {
        let code = frame.getattr("f_code").ok()?;
        let filename: String = code.getattr("co_filename").ok()?.extract().ok()?;
        let func_name: String = code.getattr("co_name").ok()?.extract().ok()?;
        let lineno: usize = frame.getattr("f_lineno").ok()?.extract().ok()?;

        if !is_internal_frame(&filename) {
            return Some(PyLocation {
                file: filename,
                line: lineno,
                function: func_name,
            });
        }

        let back = frame.getattr("f_back").ok()?;
        if back.is_none() {
            // Fall back to the outermost frame if every frame looked internal.
            return Some(PyLocation {
                file: filename,
                line: lineno,
                function: func_name,
            });
        }
        frame = back;
    }
    None
}

fn is_internal_frame(filename: &str) -> bool {
    let norm = filename.replace('\\', "/");
    if norm.starts_with("<frozen ") {
        return true;
    }
    // Skip frames inside the `datum` wrapper package (`.../datum/__init__.py`, etc.)
    // while keeping user files (including tests or examples that might live under a
    // directory named `datum-cad` or `examples/`).
    let path = Path::new(&norm);
    if let Some(parent) = path.parent().and_then(|p| p.file_name()) {
        if parent == "datum" {
            if let Some(stem) = path.file_stem().and_then(|s| s.to_str()) {
                if matches!(
                    stem,
                    "__init__"
                        | "api"
                        | "decorators"
                        | "units"
                        | "geometry"
                        | "assembly"
                        | "obligations"
                ) {
                    return true;
                }
            }
        }
    }
    false
}

/// Cached per-file line-start offsets inside the combined [`SourceMap`].
#[derive(Clone, Debug)]
struct RegisteredFile {
    /// Byte offset of this file's first byte in [`SourceRegistry::combined`].
    base_offset: usize,
    /// Byte length of this file's text.
    len: usize,
    /// 0-indexed byte offsets of the start of each line relative to `base_offset`.
    line_starts: Vec<usize>,
}

/// Accumulates referenced Python source files into a deterministic [`SourceMap`]
/// and resolves `(file, line)` pairs into byte [`Span`]s.
#[derive(Clone, Debug, Default)]
pub struct SourceRegistry {
    entry_name: String,
    combined: String,
    files: Vec<SourceFile>,
    by_path: BTreeMap<String, RegisteredFile>,
}

impl SourceRegistry {
    pub fn new(entry_name: impl Into<String>) -> Self {
        SourceRegistry {
            entry_name: entry_name.into(),
            combined: String::new(),
            files: Vec::new(),
            by_path: BTreeMap::new(),
        }
    }

    /// Ensure `path` is registered in the combined source buffer, loading it from
    /// disk once if it exists (or synthesizing placeholder lines for `<stdin>`/`<string>`).
    fn ensure_file(&mut self, path: &str, min_line: usize) -> &RegisteredFile {
        if !self.by_path.contains_key(path) {
            let text = load_source_text(path, min_line);
            self.register_file_text(path, &text);
        } else if path.starts_with('<') {
            // Synthetic `<string>` / `<stdin>` buffer: grow placeholder lines if needed.
            let need_grow = self
                .by_path
                .get(path)
                .is_some_and(|f| min_line > f.line_starts.len());
            if need_grow {
                // Keep existing offsets stable; lines beyond the synthetic text clamp cleanly.
            }
        }
        // Safe: inserted immediately above if missing.
        &self.by_path[path]
    }

    fn register_file_text(&mut self, path: &str, text: &str) {
        if self.entry_name.is_empty() {
            self.entry_name = path.to_string();
        }
        let base_offset = self.combined.len();
        self.combined.push_str(text);
        let len = text.len();
        if !text.ends_with('\n') {
            self.combined.push('\n');
        }
        let mut line_starts = vec![0usize];
        for (i, b) in text.bytes().enumerate() {
            if b == b'\n' && i + 1 < len {
                line_starts.push(i + 1);
            }
        }
        self.files.push(SourceFile {
            bundled: false,
            path: path.to_string(),
            start: base_offset,
            len,
        });
        self.by_path.insert(
            path.to_string(),
            RegisteredFile {
                base_offset,
                len,
                line_starts,
            },
        );
    }

    /// Map a captured [`PyLocation`] to a byte [`Span`] covering the trimmed content
    /// of that source line in the combined [`SourceMap`].
    pub fn span_for(&mut self, loc: &PyLocation) -> Span {
        let info = self.ensure_file(&loc.file, loc.line).clone();
        if info.len == 0 || info.line_starts.is_empty() {
            return Span::new(info.base_offset, info.base_offset);
        }
        let line_idx = loc
            .line
            .saturating_sub(1)
            .min(info.line_starts.len().saturating_sub(1));
        let rel_start = info.line_starts[line_idx];
        let rel_end_raw = info
            .line_starts
            .get(line_idx + 1)
            .copied()
            .unwrap_or(info.len);
        let file_slice = &self.combined[info.base_offset..info.base_offset + info.len];
        let line_slice = &file_slice[rel_start..rel_end_raw];
        let trimmed_end = line_slice.trim_end_matches(['\r', '\n']).len();
        let leading_ws = line_slice[..trimmed_end]
            .bytes()
            .take_while(|b| *b == b' ' || *b == b'\t')
            .count();
        let start = info.base_offset + rel_start + leading_ws;
        let end = info.base_offset + rel_start + trimmed_end;
        Span::new(start, end.max(start))
    }

    /// Capture the caller's Python location and return its [`Span`].
    pub fn capture_span(&mut self, py: Python<'_>) -> Span {
        match capture_py_location(py) {
            Some(loc) => self.span_for(&loc),
            None => Span::new(0, 0),
        }
    }

    /// Snapshot the current [`SourceMap`].
    pub fn to_source_map(&self) -> SourceMap {
        let name = if self.entry_name.is_empty() {
            "<python>".to_string()
        } else {
            self.entry_name.clone()
        };
        SourceMap::new(name, self.combined.clone(), self.files.clone())
    }
}

fn load_source_text(path: &str, min_line: usize) -> String {
    if !path.starts_with('<') {
        if let Ok(text) = fs::read_to_string(path) {
            return text;
        }
    }
    let count = min_line.max(1);
    let mut out = String::new();
    for i in 1..=count {
        out.push_str(&format!("# {path}:{i}\n"));
    }
    out
}

/// Extract `(file, line, column, trimmed_source_line)` for `span` from a [`SourceMap`].
pub fn resolve_span(map: &SourceMap, span: Span) -> (String, usize, usize, String) {
    let place = map.place(span);
    let (_, file_text, local) = map.locate(span);
    let excerpt = extract_line(file_text, local.start);
    (place.file.to_string(), place.line, place.column, excerpt)
}

fn extract_line(text: &str, offset: usize) -> String {
    if text.is_empty() {
        return String::new();
    }
    let clamped = offset.min(text.len());
    let start = text[..clamped].rfind('\n').map_or(0, |i| i + 1);
    let end = text[clamped..]
        .find('\n')
        .map_or(text.len(), |i| clamped + i);
    text[start..end].trim().to_string()
}
