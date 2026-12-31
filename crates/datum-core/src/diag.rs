//! Diagnostics: the single error/warning currency of the whole compiler.
//!
//! Every phase that can reject a program produces [`Diagnostic`] values rather
//! than panicking. Malformed *input* must NEVER panic — it yields Diagnostics.
//! A diagnostic carries a primary [`Span`] plus optional secondary [`Label`]s,
//! and renders in one of three [`Style`]s: drawn with `ariadne` (carets under the offending
//! source) in colour or without, or as plain lines.
//!
//! This type is FROZEN. Downstream stages construct Diagnostics; the CLI and
//! tests consume them.

mod repeated;

use crate::span::Span;
use ariadne::{Color, Config, Label as AriadneLabel, Report, ReportKind};

/// Severity of a diagnostic.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    /// A hard compile error: rejects the program.
    Error,
    /// A non-fatal warning.
    Warning,
    /// Informational note (e.g. "3 obligations deferred to post-build").
    Note,
}

impl Severity {
    /// The word a report calls it by.
    pub fn name(self) -> &'static str {
        match self {
            Severity::Error => "Error",
            Severity::Warning => "Warning",
            Severity::Note => "Advice",
        }
    }

    fn report_kind(self) -> ReportKind<'static> {
        match self {
            Severity::Error => ReportKind::Error,
            Severity::Warning => ReportKind::Warning,
            Severity::Note => ReportKind::Advice,
        }
    }

    fn color(self) -> Color {
        match self {
            Severity::Error => Color::Red,
            Severity::Warning => Color::Yellow,
            Severity::Note => Color::Blue,
        }
    }
}

/// A secondary annotation attached to a diagnostic, pointing at a related span
/// (e.g. "this interface declared here" alongside "...does not unify here").
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Label {
    pub span: Span,
    pub message: String,
}

impl Label {
    pub fn new(span: Span, message: impl Into<String>) -> Self {
        Label {
            span,
            message: message.into(),
        }
    }
}

/// The compiler's universal error/warning value.
///
/// `span` is the primary location the caret sits under; `labels` are secondary
/// related locations. `code` is an optional stable error code (e.g. "E0007")
/// useful for tests and documentation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    pub severity: Severity,
    pub message: String,
    pub span: Span,
    pub labels: Vec<Label>,
    pub code: Option<String>,
}

impl Diagnostic {
    /// Construct an error diagnostic at `span`.
    pub fn error(message: impl Into<String>, span: Span) -> Self {
        Diagnostic {
            severity: Severity::Error,
            message: message.into(),
            span,
            labels: Vec::new(),
            code: None,
        }
    }

    /// Construct a warning diagnostic at `span`.
    pub fn warning(message: impl Into<String>, span: Span) -> Self {
        Diagnostic {
            severity: Severity::Warning,
            message: message.into(),
            span,
            labels: Vec::new(),
            code: None,
        }
    }

    /// Construct a note diagnostic at `span`.
    pub fn note(message: impl Into<String>, span: Span) -> Self {
        Diagnostic {
            severity: Severity::Note,
            message: message.into(),
            span,
            labels: Vec::new(),
            code: None,
        }
    }

    /// Attach a stable error code (builder style).
    pub fn with_code(mut self, code: impl Into<String>) -> Self {
        self.code = Some(code.into());
        self
    }

    /// Attach a secondary label (builder style).
    pub fn with_label(mut self, label: Label) -> Self {
        self.labels.push(label);
        self
    }
}

/// One FILE's slice of a combined (multi-file) module source.
///
/// The module loader ([`crate::module`]) concatenates every loaded file into ONE
/// combined source so the rest of the compiler indexes a single string; a
/// [`SourceFile`] records where each file's text sits in it, so a diagnostic span can
/// be mapped back to the file (and line) it actually came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SourceFile {
    /// The header shown in diagnostics. Use [`Self::disk_path`] for file access.
    pub path: String,
    /// Compiled into the program. The header has no filesystem location.
    pub bundled: bool,
    /// Byte offset of the file's first byte in the combined source.
    pub start: usize,
    /// Byte length of the file's own text (the loader's newline guard excluded).
    pub len: usize,
}

impl SourceFile {
    pub fn disk_path(&self) -> Option<&std::path::Path> {
        (!self.bundled).then(|| std::path::Path::new(&self.path))
    }
}

/// The text diagnostic spans index into, plus the FILE TABLE that maps a combined
/// offset back to its file.
///
/// A single-source compile has an empty file table: every span renders against
/// `text` under `name`, exactly as [`render_all`] does. A module compile carries one
/// [`SourceFile`] per loaded file; [`render_all_mapped`] then shows each caret under
/// the IMPORTED file's own path and line — never the entry file's name with a line
/// number counted through the concatenation.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SourceMap {
    /// The fallback header name (the entry path) for a span no file covers.
    pub name: String,
    /// The (combined) source text every span indexes into.
    pub text: String,
    /// The files, in ascending `start` order (the loader's concatenation order).
    pub files: Vec<SourceFile>,
}

impl SourceMap {
    /// A single-file map: every span renders against `text` under `name`.
    pub fn single(name: impl Into<String>, text: impl Into<String>) -> Self {
        SourceMap {
            name: name.into(),
            text: text.into(),
            files: Vec::new(),
        }
    }

    /// A combined-source map with its file table (ascending `start`).
    pub fn new(name: impl Into<String>, text: impl Into<String>, files: Vec<SourceFile>) -> Self {
        SourceMap {
            name: name.into(),
            text: text.into(),
            files,
        }
    }

    /// Resolve a combined span to `(header path, that file's text, span local to it)`.
    ///
    /// The owning file is the LAST one starting at or before `span.start` (a span at
    /// a file's very end — "unexpected end of input" — still belongs to it). The local
    /// span is clamped into the file, so a malformed span can never index past it.
    /// With no file table (or a span before the first file) the whole text is used
    /// under the fallback name — the single-source behavior. Never panics.
    pub fn locate(&self, span: Span) -> (&str, &str, Span) {
        let idx = self.files.partition_point(|f| f.start <= span.start);
        let Some(file) = idx.checked_sub(1).and_then(|i| self.files.get(i)) else {
            return (&self.name, &self.text, span);
        };
        let end = (file.start + file.len).min(self.text.len());
        let start = file.start.min(end);
        // A span that is not on char boundaries (never produced by the lexer, but a
        // bad span must not panic) falls back to the whole text.
        let Some(text) = self.text.get(start..end) else {
            return (&self.name, &self.text, span);
        };
        let local_start = span.start.saturating_sub(start).min(text.len());
        let local_end = span
            .end
            .saturating_sub(start)
            .min(text.len())
            .max(local_start);
        (&file.path, text, Span::new(local_start, local_end))
    }
}

/// How a diagnostic is written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Style {
    /// The source with carets and boxes under it, in colour: a person at a terminal.
    Colour,
    /// The same drawing without colour codes.
    Drawn,
    /// The same facts as lines of text, with nothing drawn: a program, a log, an agent.
    Plain,
}

/// Where a span stands in its file. Lines and columns count from 1, columns in characters;
/// the end is the place right after the span's last character.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Place<'a> {
    pub file: &'a str,
    pub line: usize,
    pub column: usize,
    pub end_line: usize,
    pub end_column: usize,
    /// The file's own text.
    text: &'a str,
}

impl Place<'_> {
    /// `file:line:column-column`, or `file:line:column-line:column` over several lines.
    fn shown(&self) -> String {
        let Place {
            file, line, column, ..
        } = self;
        let end = match (self.end_line, self.end_column) {
            (l, c) if (l, c) == (*line, *column) => String::new(),
            (l, c) if l == *line => format!("-{c}"),
            (l, c) => format!("-{l}:{c}"),
        };
        format!("{file}:{line}:{column}{end}")
    }

    /// The source lines it covers, each with its number: of more than three the first and the
    /// last.
    fn lines(&self) -> String {
        let width = self.end_line.to_string().len();
        let skips = self.end_line - self.line > 2;
        let mut out = String::new();
        for (i, text) in (1..).zip(self.text.lines()).skip(self.line - 1) {
            if i > self.end_line {
                break;
            }
            if skips && i > self.line && i < self.end_line {
                if i == self.line + 1 {
                    out += &format!("    {:>width$} | ...\n", "");
                }
                continue;
            }
            out += &format!("    {i:>width$} | {}\n", text.trim_end());
        }
        out
    }
}

/// Line and column, from 1, of a byte offset; one past the end or inside a character counts as
/// the place before it.
fn line_column(text: &str, at: usize) -> (usize, usize) {
    let mut at = at.min(text.len());
    while !text.is_char_boundary(at) {
        at -= 1;
    }
    let before = &text[..at];
    let start = before.rfind('\n').map_or(0, |n| n + 1);
    (
        before.matches('\n').count() + 1,
        before[start..].chars().count() + 1,
    )
}

impl SourceMap {
    /// Where `span` stands in the file it belongs to ([`SourceMap::locate`]).
    pub fn place(&self, span: Span) -> Place<'_> {
        let (file, text, local) = self.locate(span);
        let (line, column) = line_column(text, local.start);
        let (end_line, end_column) = line_column(text, local.end.max(local.start));
        Place {
            file,
            line,
            column,
            end_line,
            end_column,
            text,
        }
    }
}

impl Diagnostic {
    /// Whether it is about the design as a whole: no place in the source belongs to it.
    pub fn is_unplaced(&self) -> bool {
        self.span == Span::new(0, 0) && self.labels.is_empty()
    }

    /// Render this diagnostic against a [`SourceMap`]: every span is shown in the FILE it
    /// belongs to (a label may sit in a different file than the primary).
    ///
    /// Never panics: a span outside the source is clamped to it.
    pub fn render_mapped(&self, map: &SourceMap, style: Style) -> String {
        match style {
            Style::Colour => self.drawn(map, true),
            Style::Drawn => self.drawn(map, false),
            Style::Plain => None,
        }
        .unwrap_or_else(|| self.plain(map))
    }

    /// `ariadne`'s drawing; `None` if it cannot be made.
    fn drawn(&self, map: &SourceMap, colour: bool) -> Option<String> {
        // byte -> char offset within one file's text: our spans are BYTE offsets, ariadne
        // indexes by CHAR.
        fn to_chars(text: &str, s: Span) -> std::ops::Range<usize> {
            let conv = |byte: usize| -> usize {
                let byte = byte.min(text.len());
                text.char_indices().take_while(|(i, _)| *i < byte).count()
            };
            let start = conv(s.start);
            start..conv(s.end).max(start)
        }
        // Every file a span lands in, keyed by its header path (ordered, so the cache
        // contents are deterministic).
        let mut texts: std::collections::BTreeMap<String, String> =
            std::collections::BTreeMap::new();
        let mut place = |s: Span| -> (String, std::ops::Range<usize>) {
            let (path, text, local) = map.locate(s);
            texts
                .entry(path.to_string())
                .or_insert_with(|| text.to_string());
            (path.to_string(), to_chars(text, local))
        };

        let primary = place(self.span);
        let labels: Vec<((String, std::ops::Range<usize>), &str)> = self
            .labels
            .iter()
            .map(|l| (place(l.span), l.message.as_str()))
            .collect();

        let mut report = Report::build(self.severity.report_kind(), primary.clone())
            .with_config(Config::default().with_color(colour))
            .with_message(&self.message);
        if let Some(code) = &self.code {
            report = report.with_code(code);
        }
        report = report.with_label(
            AriadneLabel::new(primary)
                .with_message(&self.message)
                .with_color(self.severity.color()),
        );
        for (span, message) in labels {
            report = report.with_label(
                AriadneLabel::new(span)
                    .with_message(message)
                    .with_color(Color::Cyan),
            );
        }

        let mut buf = Vec::new();
        report
            .finish()
            .write(ariadne::sources(texts), &mut buf)
            .ok()?;
        String::from_utf8(buf).ok()
    }

    /// `[E0100] Error`
    fn kind(&self) -> String {
        let name = self.severity.name();
        match &self.code {
            Some(code) => format!("[{code}] {name}"),
            None => name.into(),
        }
    }

    /// ```text
    /// [E0100] Error: unknown name `nope`
    ///   at lib.datum:3:12-16
    ///     3 |     return nope;
    ///   at entry.datum:3:10-16: called here
    ///     3 |     emit lib::f();
    /// ```
    fn plain(&self, map: &SourceMap) -> String {
        let (kind, place) = (self.kind(), map.place(self.span));
        if self.is_unplaced() {
            // The first line of the file would only mislead.
            return format!("{kind}: {}\n  in {}\n", self.message, place.file);
        }
        let at = place.shown();
        format!("{kind}: {}\n  at {at}\n", self.message) + &self.quoted(map)
    }

    /// One more of the wording of an earlier one. `own`: what its message says otherwise; of its
    /// labels those marked in `labels` are told. An error has all that [`Self::plain`] writes
    /// under its place.
    ///
    /// ```text
    /// [W0486] Warning again at lib.datum:7:12-31: radius 4.5 mm
    /// ```
    fn plain_again(&self, map: &SourceMap, own: &str, labels: &[bool]) -> String {
        let place = map.place(self.span);
        let at = match self.is_unplaced() {
            true => format!("in {}", place.file),
            false => format!("at {}", place.shown()),
        };
        let colon = if own.is_empty() { "" } else { ": " };
        let mut out = format!("{} again {at}{colon}{own}\n", self.kind());
        if self.severity == Severity::Error && !self.is_unplaced() {
            return out + &self.quoted(map);
        }
        for (label, _) in self.labels.iter().zip(labels).filter(|(_, told)| **told) {
            out += &label.plain(map);
        }
        out
    }

    /// The source lines of its place, then its labels with theirs. A line is quoted once.
    fn quoted(&self, map: &SourceMap) -> String {
        let mut quoted: Vec<(&str, usize, usize)> = Vec::new();
        let mut lines = |span: Span| {
            let place = map.place(span);
            let lines = (place.file, place.line, place.end_line);
            if quoted.contains(&lines) {
                return String::new();
            }
            quoted.push(lines);
            place.lines()
        };
        let mut out = lines(self.span);
        for label in &self.labels {
            out += &label.plain(map);
            out += &lines(label.span);
        }
        out
    }
}

impl Label {
    fn plain(&self, map: &SourceMap) -> String {
        format!("  at {}: {}\n", map.place(self.span).shown(), self.message)
    }
}

/// The order diagnostics are shown in: that of the source, whatever order they were found in.
pub fn in_source_order(diags: &[Diagnostic]) -> Vec<&Diagnostic> {
    let mut sorted: Vec<&Diagnostic> = diags.iter().collect();
    sorted.sort_by_key(|d| (d.span.start, d.span.end, d.severity));
    sorted
}

/// Render a batch of diagnostics against a [`SourceMap`], [`in_source_order`]. Each is shown
/// under the path + line of the file its span came from, so an error raised inside an IMPORTED
/// module points at that module's file.
///
/// In [`Style::Plain`] those of one code, severity and wording stand together, at the first of
/// them: it is written in full, of the others only the place and what is different. (The wording
/// is the text of a message and its labels without the numbers and the quoted names.)
pub fn render_all_mapped(diags: &[Diagnostic], map: &SourceMap, style: Style) -> String {
    let sorted = in_source_order(diags);
    if style == Style::Plain {
        let groups = repeated::groups(&sorted);
        return groups.iter().map(|group| group.plain(map)).collect();
    }
    let drawn = sorted.iter().map(|d| d.render_mapped(map, style) + "\n");
    drawn.collect()
}

/// [`render_all_mapped`] for one source without a file table.
pub fn render_all(diags: &[Diagnostic], filename: &str, source: &str, style: Style) -> String {
    render_all_mapped(diags, &SourceMap::single(filename, source), style)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_caret_column_is_a_char_offset_not_a_byte_offset() {
        // Spans are BYTE offsets; ariadne indexes by CHAR. An em-dash `—` (3 bytes,
        // 1 char) before the span must not shift the reported column. In "x — yy zz"
        // the second `zz` is at CHAR column 8; its BYTE offset is 10 (the em-dash adds
        // 2 extra bytes), so without the byte→char conversion the caret would render
        // at column 10.
        let source = "x — yy zz";
        let start = source.find("zz").expect("zz present"); // a BYTE offset
        let d = Diagnostic::error("here", Span::new(start, start + 2));
        let plain = render_all(&[d], "t.datum", source, Style::Drawn);
        assert!(
            plain.contains("t.datum:1:8"),
            "the caret should sit at CHAR column 8 (under `zz`), got:\n{plain}"
        );
        assert!(
            !plain.contains("t.datum:1:10"),
            "must not report the raw BYTE column, got:\n{plain}"
        );
    }

    /// A two-file combined source the way the module loader builds it: each file's
    /// text followed by a newline guard.
    fn two_files() -> SourceMap {
        let entry = "import \"lib.datum\";\nfn main() {\n    emit lib::f();\n}\n";
        let lib = "pub fn f() -> Solid {\n    // two\n    return nope;\n}\n";
        let text = format!("{entry}\n{lib}\n");
        SourceMap::new(
            "entry.datum",
            text,
            vec![
                SourceFile {
                    bundled: false,
                    path: "entry.datum".into(),
                    start: 0,
                    len: entry.len(),
                },
                SourceFile {
                    bundled: false,
                    path: "lib.datum".into(),
                    start: entry.len() + 1,
                    len: lib.len(),
                },
            ],
        )
    }

    #[test]
    fn locate_maps_a_combined_span_to_its_own_file_and_local_offset() {
        let map = two_files();
        let at = map.text.find("nope").expect("nope");
        let (path, text, local) = map.locate(Span::new(at, at + 4));
        assert_eq!(path, "lib.datum");
        assert_eq!(&text[local.start..local.end], "nope");
        // A span in the entry file stays there.
        let (path, _, local) = map.locate(Span::new(0, 6));
        assert_eq!((path, local.start, local.end), ("entry.datum", 0, 6));
        // An out-of-range span is clamped into the last file, never a panic.
        let (path, text, local) = map.locate(Span::new(10_000, 10_005));
        assert_eq!(path, "lib.datum");
        assert!(local.start <= text.len() && local.end <= text.len());
    }

    #[test]
    fn an_error_in_an_imported_file_renders_under_that_file_and_line() {
        let map = two_files();
        let at = map.text.find("nope").expect("nope");
        let d = Diagnostic::error("unknown name", Span::new(at, at + 4)).with_code("E0001");
        let plain = render_all_mapped(&[d], &map, Style::Drawn);
        assert!(
            plain.contains("lib.datum:3:12"),
            "expected lib.datum:3:12, got:\n{plain}"
        );
        assert!(
            !plain.contains("entry.datum:"),
            "must not name the entry file:\n{plain}"
        );
    }

    #[test]
    fn a_label_in_another_file_renders_under_its_own_file() {
        let map = two_files();
        let at = map.text.find("nope").expect("nope");
        let call = map.text.find("lib::f").expect("call");
        let d = Diagnostic::error("bad", Span::new(at, at + 4))
            .with_label(Label::new(Span::new(call, call + 6), "called here"));
        let plain = d.render_mapped(&map, Style::Drawn);
        assert!(
            plain.contains("lib.datum:3:12"),
            "primary in lib.datum:\n{plain}"
        );
        assert!(
            plain.contains("entry.datum:3:"),
            "label in entry.datum:\n{plain}"
        );
        assert!(plain.contains("called here"), "label text kept:\n{plain}");
    }

    #[test]
    fn only_the_coloured_style_has_escapes_and_only_the_plain_one_no_drawing() {
        let map = two_files();
        let at = map.text.find("nope").expect("nope");
        let d = Diagnostic::error("bad", Span::new(at, at + 4)).with_code("E0100");
        let shown = |style| d.render_mapped(&map, style);
        assert!(shown(Style::Colour).contains('\u{1b}'));
        assert!(!shown(Style::Drawn).contains('\u{1b}'));
        assert!(shown(Style::Drawn).contains('╭'));
        assert!(shown(Style::Plain).is_ascii(), "{}", shown(Style::Plain));
        for style in [Style::Drawn, Style::Plain] {
            assert!(shown(style).starts_with("[E0100] Error: bad\n"));
        }
    }

    #[test]
    fn the_plain_style_says_all_that_the_drawing_shows() {
        let map = two_files();
        let at = map.text.find("nope").expect("nope");
        let call = map.text.find("lib::f").expect("call");
        let d = Diagnostic::error("unknown name `nope`", Span::new(at, at + 4))
            .with_code("E0100")
            .with_label(Label::new(Span::new(call, call + 6), "called here"))
            .with_label(Label::new(Span::new(at - 7, at + 4), "in this statement"));
        assert_eq!(
            render_all_mapped(&[d], &map, Style::Plain),
            "[E0100] Error: unknown name `nope`\n  \
               at lib.datum:3:12-16\n    \
                 3 |     return nope;\n  \
               at entry.datum:3:10-16: called here\n    \
                 3 |     emit lib::f();\n  \
               at lib.datum:3:5-16: in this statement\n"
        );
    }

    #[test]
    fn a_long_span_quotes_its_first_and_last_line() {
        let source = "fn f() {\n  a\n  b\n  c\n}\n";
        let quoted = |lines: usize| {
            let end = source
                .lines()
                .take(lines)
                .map(|l| l.len() + 1)
                .sum::<usize>()
                - 1;
            let d = Diagnostic::warning("w", Span::new(0, end));
            render_all(&[d], "t.datum", source, Style::Plain)
        };
        assert_eq!(
            quoted(3),
            "Warning: w\n  at t.datum:1:1-3:4\n    1 | fn f() {\n    2 |   a\n    3 |   b\n"
        );
        assert_eq!(
            quoted(5),
            "Warning: w\n  at t.datum:1:1-5:2\n    1 | fn f() {\n      | ...\n    5 | }\n"
        );
    }

    #[test]
    fn what_has_no_place_names_only_the_file() {
        let d = Diagnostic::note("about the design", Span::new(0, 0)).with_code("N0001");
        assert_eq!(
            render_all(&[d], "t.datum", "fn main() {}", Style::Plain),
            "[N0001] Advice: about the design\n  in t.datum\n"
        );
    }

    #[test]
    fn no_span_makes_a_style_panic() {
        let source = "a — b";
        for (start, end) in [(3, 4), (0, 99), (99, 120), (5, 2), (7, 7)] {
            for style in [Style::Colour, Style::Drawn, Style::Plain] {
                let d = Diagnostic::error("here", Span::new(start, end));
                assert!(render_all(&[d], "t.datum", source, style).contains("here"));
            }
        }
    }
}
