//! `datum help <name>`: what the manuals say about ONE thing. They are far too long to read for
//! a signature, so they are part of the program and only the passages about the name are printed:
//! a builtin or any other name of the language, an error code, a section (`9.6`), a command, the verdicts
//! `NO-ORDER` and `INDETERMINATE`, one of the two short guides, the records of `datum assembly --json`, or
//! the list of all builtins.

use std::process::ExitCode;

use datum_core::module::{LINKS, LINKS_IMPORT};

use crate::report::{self, is_code};

mod mechanisms;

/// The guides, printed whole.
const GUIDES: [(&str, &str); 2] = [
    ("quickstart", include_str!("../../../docs/QUICKSTART.md")),
    ("mechanisms", include_str!("../../../docs/MECHANISMS.md")),
];

/// The section of CLI.md on what `datum assembly` hands out, as `datum help records`.
const RECORDS: (&str, &str) = ("records", "What `datum assembly` hands out");

/// `datum help builtins`: the signatures in the tables of LANGUAGE.md.
const BUILTINS: &str = "builtins";

/// What the second column of a table of signatures is called.
const SIGNATURE_COLUMN: [&str; 5] = [
    "Signature",
    "Arity",
    "Arguments",
    "Argument types",
    "Argument types in order",
];

const CLI: Manual = Manual {
    name: "CLI.md",
    text: include_str!("../../../docs/CLI.md"),
};
const LANGUAGE: Manual = Manual {
    name: "LANGUAGE.md",
    text: include_str!("../../../LANGUAGE.md"),
};
const AUTHORING: Manual = Manual {
    name: "AUTHORING.md",
    text: include_str!("../../../docs/AUTHORING.md"),
};
const ERRORS: Manual = Manual {
    name: "ERRORS.md",
    text: include_str!("../../../docs/ERRORS.md"),
};

/// About how many bytes are printed of what the manuals say about a name (`--all`: everything).
const ENOUGH: usize = 3500;

/// A longer section is printed only up to its first subsection, with the list of them.
const SECTION: usize = 3 * ENOUGH;

struct Manual {
    name: &'static str,
    text: &'static str,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    /// A table row with its cells.
    Row,
    /// A paragraph, or an item of a list with everything indented below it.
    Text,
    /// The inside of a fence.
    Code,
}

/// A piece of a manual that makes sense by itself.
#[derive(Clone, Copy, Debug)]
struct Block {
    manual: &'static str,
    /// The heading it stands under, without the `#`s.
    section: &'static str,
    kind: Kind,
    text: &'static str,
}

impl Manual {
    fn blocks(&self) -> Vec<Block> {
        let mut out = Vec::new();
        let mut section = "";
        let mut at = 0;
        while at < self.text.len() {
            let rest = &self.text[at..];
            let line = first_line(rest);
            let (kind, text, len) = if line.starts_with("```") {
                let inside = line.len() + 1;
                let end = rest[inside..].find("\n```").unwrap_or(rest.len() - inside);
                let closing = inside + end + 1;
                let len = closing + first_line(rest.get(closing..).unwrap_or("")).len() + 1;
                (Kind::Code, &rest[inside..inside + end], len)
            } else if let Some(title) = heading(line) {
                section = title;
                at += line.len() + 1;
                continue;
            } else if line.trim().is_empty() || line.trim() == "---" {
                at += line.len() + 1;
                continue;
            } else if line.starts_with('|') {
                (Kind::Row, line, line.len() + 1)
            } else {
                let len = text_len(rest);
                (Kind::Text, rest[..len].trim_end(), len)
            };
            if !(kind == Kind::Row && text.starts_with("|--")) {
                out.push(Block {
                    manual: self.name,
                    section,
                    kind,
                    text,
                });
            }
            at += len;
        }
        out
    }

    /// The text of the section with this number or title, its subsections with it.
    fn section(&self, wanted: &str) -> Option<&'static str> {
        let mut start = None;
        let mut fenced = false;
        let mut at = 0;
        for line in self.text.split_inclusive('\n') {
            fenced ^= line.starts_with("```");
            let level = line.bytes().take_while(|b| *b == b'#').count();
            if !fenced && level > 0 {
                match start {
                    Some((from, above)) if level <= above => return Some(&self.text[from..at]),
                    None => {
                        let title = line.trim_start_matches('#').trim();
                        if section_number(title) == wanted || title.eq_ignore_ascii_case(wanted) {
                            start = Some((at, level));
                        }
                    }
                    _ => {}
                }
            }
            at += line.len();
        }
        start.map(|(from, _)| &self.text[from..])
    }
}

/// The section `text` as `datum help` prints it: a long one only as far as it speaks for itself.
fn section_shown(text: &str, all: bool) -> String {
    let mut titles = Vec::new();
    let mut intro = text.len();
    let mut fenced = false;
    let mut at = 0;
    for line in text.split_inclusive('\n') {
        fenced ^= line.starts_with("```");
        if let Some(title) = heading(line.trim_end()).filter(|_| !fenced && at > 0) {
            intro = intro.min(at);
            titles.push(title);
        }
        at += line.len();
    }
    if all || text.len() <= SECTION || titles.is_empty() {
        return unlinked(text);
    }
    let mut out = unlinked(&text[..intro]);
    out += "Sections in it (`datum help` with the number or the title):\n";
    for title in titles {
        out += &format!("  {}\n", unlinked(title));
    }
    // The number where it has one: a title may hold what a shell reads otherwise.
    let title = heading(first_line(text)).unwrap_or_default();
    let name = match section_number(title) {
        "" => format!("'{title}'"),
        number => number.to_string(),
    };
    out + &format!(
        "\nThe whole section, {} KB: datum help {name} --all\n",
        text.len() / 1000
    )
}

fn first_line(text: &str) -> &str {
    text.split('\n').next().unwrap_or("")
}

fn heading(line: &str) -> Option<&str> {
    let title = line.trim_start_matches('#');
    (title.len() < line.len() && title.starts_with(' ')).then(|| title.trim())
}

fn item(line: &str) -> bool {
    let digits = line.bytes().take_while(u8::is_ascii_digit).count();
    line.starts_with("- ") || (digits > 0 && line[digits..].starts_with(". "))
}

/// How long the paragraph or list item is that `text` begins with.
fn text_len(text: &str) -> usize {
    let mut len = 0;
    let mut lines = text.split_inclusive('\n').peekable();
    while let Some(line) = lines.next() {
        len += line.len();
        let Some(next) = lines.peek() else { break };
        if line.trim().is_empty() {
            // Past a blank line only what is indented still belongs to it.
            if !next.starts_with("  ") {
                break;
            }
        } else if item(next)
            || next.starts_with("```")
            || next.starts_with('|')
            || heading(next).is_some()
        {
            break;
        }
    }
    len
}

/// `9.6` of `9.6 Springs`, `0` of `0. Limits`.
fn section_number(title: &str) -> &str {
    title
        .split(' ')
        .next()
        .filter(|n| n.starts_with(|c: char| c.is_ascii_digit()))
        .unwrap_or("")
        .trim_end_matches('.')
}

impl Block {
    /// The code spans of `text`.
    fn spans(text: &'static str) -> impl Iterator<Item = &'static str> {
        text.split('`').skip(1).step_by(2)
    }

    /// What it is about: the names its first cell holds, or the one its text begins with.
    fn subjects(&self) -> Vec<&'static str> {
        match self.kind {
            Kind::Code => Vec::new(),
            Kind::Row => {
                let cell = self.text.trim_start_matches('|');
                let end = cell_end(cell);
                let cell = &cell[..end];
                let bare = cell.trim().trim_matches('*');
                if is_code(bare) {
                    vec![bare]
                } else {
                    Self::spans(cell).map(head).collect()
                }
            }
            Kind::Text => {
                let start = self
                    .text
                    .trim_start_matches(|c: char| c.is_ascii_digit() || "-*. ".contains(c));
                match start.strip_prefix('`') {
                    Some(_) => Self::spans(start).take(1).map(head).collect(),
                    None => Vec::new(),
                }
            }
        }
    }

    /// How often `name` is written as code in it.
    fn mentions(&self, name: &str) -> usize {
        match self.kind {
            Kind::Code => self
                .text
                .split(|c: char| !(c.is_alphanumeric() || c == '_'))
                .filter(|word| *word == name)
                .count(),
            _ => Self::spans(self.text).filter(|s| head(s) == name).count(),
        }
    }

    /// The cells of a row.
    fn cells(&self) -> Vec<&'static str> {
        let mut rest = self.text.trim_matches('|');
        let mut cells = Vec::new();
        while !rest.is_empty() {
            let end = cell_end(rest);
            cells.push(rest[..end].trim());
            rest = rest.get(end + 1..).unwrap_or("");
        }
        cells
    }

    fn print(&self) -> String {
        match self.kind {
            Kind::Row => format!("  {}\n", unescaped(&unlinked(&self.cells().join(" | ")))),
            Kind::Text => indented(&unlinked(self.text)),
            Kind::Code => indented(self.text),
        }
    }
}

/// A `|` inside a cell is written `\|`.
fn unescaped(cell: &str) -> String {
    cell.replace("\\|", "|")
}

/// Where the first cell of a table row ends (`\|` is part of it).
fn cell_end(row: &str) -> usize {
    let bytes = row.as_bytes();
    (0..bytes.len())
        .find(|&i| bytes[i] == b'|' && (i == 0 || bytes[i - 1] != b'\\'))
        .unwrap_or(bytes.len())
}

/// The name a code span begins with: `bolt` of `bolt(a, b, screw)`.
fn head(span: &str) -> &str {
    let span = span.trim_start();
    let end = span
        .find(|c: char| !(c.is_alphanumeric() || c == '_'))
        .unwrap_or(span.len());
    if end == 0 {
        span
    } else {
        &span[..end]
    }
}

fn indented(text: &str) -> String {
    text.lines()
        .map(|l| {
            if l.is_empty() {
                "\n".to_string()
            } else {
                format!("  {l}\n")
            }
        })
        .collect()
}

/// `[§8.5](#85-text-on-parts)` → `§8.5`: a link leads nowhere on a command line.
fn unlinked(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(open) = rest.find('[') {
        let after = &rest[open + 1..];
        let link = after.find("](").and_then(|mid| {
            let end = after[mid..].find(')')? + mid;
            let label = &after[..mid];
            // Not `[Length, …]` with a link somewhere behind it.
            (!label.contains('[')).then_some((label, end))
        });
        out.push_str(&rest[..open]);
        match link {
            Some((label, end)) => {
                out.push_str(label);
                rest = &after[end + 1..];
            }
            None => {
                out.push('[');
                rest = after;
            }
        }
    }
    out + rest
}

/// What the manuals say about `name`, best first; `true`: more than a mention.
fn passages(name: &str) -> Vec<(Block, bool)> {
    let code = is_code(name);
    let blocks: Vec<Block> = if code {
        [&ERRORS, &LANGUAGE].map(Manual::blocks).concat()
    } else {
        [&LANGUAGE, &AUTHORING].map(Manual::blocks).concat()
    };
    let mut about: Vec<(usize, Block)> = Vec::new();
    let mut mentions: Vec<(usize, Block)> = Vec::new();
    for b in blocks {
        // `### E0110 — …`: the whole section; `### E0122–E0128`: an introduction to many.
        let titled = code
            && b.manual == ERRORS.name
            && b.section
                .split('—')
                .next()
                .is_some_and(|t| t.contains(name) && !t.contains('–'));
        let subject = b.subjects().contains(&name);
        let n = b.mentions(name);
        if titled {
            about.push((0, b));
        } else if subject {
            about.push((if b.kind == Kind::Row { 1 } else { 2 }, b));
        } else if n > 0 {
            let in_its_section = Block::spans(b.section).any(|s| head(s) == name);
            mentions.push((n + if in_its_section { 100 } else { 0 }, b));
        }
    }
    about.sort_by_key(|(rank, _)| *rank);
    mentions.sort_by_key(|(n, b)| (std::cmp::Reverse(*n), b.text.len()));
    let about = about.into_iter().map(|(_, b)| (b, true));
    about
        .chain(mentions.into_iter().map(|(_, b)| (b, false)))
        .collect()
}

/// The public definitions in the module, with their leading documentation.
fn library_help(source: &str, wanted: Option<&str>) -> Option<String> {
    let mut out = String::new();
    for item in datum_core::parser::parse_source(source).program {
        let datum_core::ast::Item::Fn(f) = item else {
            continue;
        };
        if !f.vis.is_public() || f.is_main() || wanted.is_some_and(|n| n != f.name.node) {
            continue;
        }
        let before = source.get(..f.span.start)?.trim_end_matches([' ', '\t']);
        let comments = before
            .split_inclusive('\n')
            .rev()
            .take_while(|line| line.trim_start().starts_with("///"))
            .map(str::len)
            .sum::<usize>();
        if !out.is_empty() {
            out.push('\n');
        }
        out.push_str(source.get(before.len() - comments..f.span.end)?);
        out.push('\n');
    }
    (!out.is_empty()).then_some(out)
}

/// The passages about `name` as text; `None` if the manuals do not know it.
fn about(name: &str, all: bool) -> Option<String> {
    if name == LINKS_IMPORT {
        return library_help(LINKS, None);
    }
    if let Some(function) = name.strip_prefix("links::") {
        return library_help(LINKS, Some(function));
    }
    if let Some((_, advice)) = mechanisms::ADVICE
        .iter()
        .find(|(terms, _)| terms.iter().any(|term| name.eq_ignore_ascii_case(term)))
    {
        let mut answer = format!("{advice}\n");
        if name.eq_ignore_ascii_case("slot") {
            if let Some(rounding) = manual_passages("slot", all) {
                answer.push('\n');
                answer.push_str(&rounding);
            }
        }
        return Some(answer);
    }
    manual_passages(name, all)
}

fn manual_passages(name: &str, all: bool) -> Option<String> {
    let found = passages(name);
    if found.is_empty() {
        return None;
    }
    // Beside its own signature a definition has an example where it calls the name twice.
    let call = format!("{name}(");
    let has_example = |b: &Block| b.text.matches(&call).count() >= 2;
    let mut shown: Vec<Block> = Vec::new();
    let mut size = 0;
    for (b, defines) in &found {
        // A mention adds something only while little is said, still less where there is an
        // example, and a program that happens to use the name never does.
        let enough = if shown.iter().any(has_example) {
            ENOUGH / 9
        } else {
            ENOUGH / 3
        };
        let tells = *defines || (b.kind != Kind::Code && size < enough && b.mentions(name) >= 2);
        let fits = size + b.text.len() <= ENOUGH;
        if all || shown.is_empty() || (tells && fits) {
            size += b.text.len();
            shown.push(*b);
        }
    }
    // One example, the shortest there is, unless the text has one.
    let without = !shown.iter().any(has_example);
    let example = (found.iter().map(|(b, _)| *b))
        .filter(|b| b.kind == Kind::Code && b.text.contains(&call) && without)
        .filter(|b| !shown.iter().any(|s| std::ptr::eq(s.text, b.text)))
        .min_by_key(|b| b.text.len());
    shown.extend(example);
    let example = example.map(|e| e.text);
    let mut out = String::new();
    let mut under = ("", "");
    for b in &shown {
        if (b.manual, b.section) != under {
            under = (b.manual, b.section);
            if !out.is_empty() {
                out.push('\n');
            }
            out += &format!("{}: {}\n", b.manual, unlinked(b.section));
        }
        if example.is_some_and(|e| std::ptr::eq(b.text, e)) {
            out += "  Example:\n";
        }
        out += &b.print();
    }
    let left = found.len() - shown.len();
    if left > 0 {
        let plural = if left == 1 { "" } else { "s" };
        out += &format!("\n{left} more passage{plural}: datum help {name} --all\n");
    }
    Some(out)
}

/// A signature in a table of LANGUAGE.md.
struct Form {
    /// The title of the numbered section it stands in.
    section: &'static str,
    /// Which table of the manual.
    table: usize,
    signature: String,
    returns: Option<&'static str>,
}

/// `f(a)` and `f(a, b)` as one, `f(a[, b])`, if that is how they differ.
fn with_optional(short: &str, long: &str) -> Option<String> {
    let start = short.strip_suffix(')')?;
    let more = long.strip_prefix(start)?.strip_suffix(')')?;
    Some(format!("{start}[{more}])"))
}

/// Every signature in the tables of LANGUAGE.md, in their order.
fn forms() -> Vec<Form> {
    let blocks = LANGUAGE.blocks();
    let tables = blocks.chunk_by(|a, b| (a.kind, a.section) == (b.kind, b.section));
    let mut forms = Vec::new();
    let mut section = "";
    for (table, rows) in tables.enumerate() {
        let [header, rows @ ..] = rows else { continue };
        if !section_number(header.section).is_empty() {
            section = header.section.split(" — ").next().unwrap_or_default();
        }
        let columns = header.cells();
        let of_signatures = columns.get(1).is_some_and(|c| SIGNATURE_COLUMN.contains(c));
        if header.kind != Kind::Row || !of_signatures {
            continue;
        }
        let result = columns
            .iter()
            .position(|c| ["Returns", "Result"].contains(c));
        for row in rows {
            let cells = row.cells();
            let returns = result
                .and_then(|i| cells.get(i))
                .and_then(|cell| Block::spans(cell).next())
                .filter(|result| !["Unit", "()"].contains(result));
            for span in Block::spans(cells[0]).filter(|s| s.contains('(')) {
                let signature = unescaped(span).replace(" [", "[");
                let last = forms.last_mut().filter(|f: &&mut Form| f.table == table);
                let both = last.and_then(|f| Some((with_optional(&f.signature, &signature)?, f)));
                match both {
                    Some((both, last)) => last.signature = both,
                    None => forms.push(Form {
                        section,
                        table,
                        signature,
                        returns,
                    }),
                }
            }
        }
    }
    forms
}

/// All builtins, a line each. One that several tables have stands where most is said of it: in
/// the last section that has it (`ride`: 9.4, not 9), there in the first table.
fn builtins() -> String {
    let forms = forms();
    let home = |name: &str| {
        let mut same = forms.iter().filter(|f| head(&f.signature) == name);
        let section = same.clone().next_back()?.section;
        same.find(|f| f.section == section).map(|f| f.table)
    };
    let mut out = String::from(
        "Every builtin by section of LANGUAGE.md. Indented calls share the return type above.\n",
    );
    let mut under = "";
    let mut previous = None;
    for form in &forms {
        if home(head(&form.signature)) != Some(form.table) {
            continue;
        }
        if form.section != under {
            under = form.section;
            previous = None;
            out += &format!("\n{}\n", section_number(under));
        }
        let same = form.returns.is_some() && form.returns == previous;
        previous = form.returns;
        if same {
            out.push_str("  ");
        }
        out += &form.signature;
        if let Some(returns) = form.returns.filter(|_| !same) {
            out += &format!(" -> {returns}");
        }
        out.push('\n');
    }
    out
}

/// The names `datum help` knows, for a word it does not.
fn close_to(word: &str) -> Vec<String> {
    let blocks = [&LANGUAGE, &AUTHORING].map(Manual::blocks).concat();
    let mut names: Vec<&str> = blocks
        .iter()
        .filter(|b| b.kind == Kind::Row)
        .flat_map(Block::subjects)
        .filter(|n| {
            datum_core::typeck::is_builtin_name(n)
                || datum_core::typeck::is_yielding_builtin(n)
                || datum_core::types::Type::from_builtin_name(n).is_some()
        })
        .chain(GUIDES.map(|(name, _)| name))
        .chain([
            RECORDS.0,
            BUILTINS,
            LINKS_IMPORT,
            "links::hinge_pin",
            "links::pin_slot",
            "links::leadscrew",
        ])
        .collect();
    names.sort_unstable();
    names.dedup();
    let word = word.to_lowercase();
    let mut near: Vec<(f64, &str)> = names
        .into_iter()
        .map(|n| {
            let part = if n.contains(&word) { 0.5 } else { 0.0 };
            (strsim::jaro_winkler(&word, &n.to_lowercase()) + part, n)
        })
        .collect();
    near.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(b.1)));
    let count = near
        .iter()
        .take_while(|(score, _)| *score > 0.8)
        .count()
        .clamp(1, 6);
    near.into_iter()
        .take(count)
        .map(|(_, n)| format!("`{n}`"))
        .collect()
}

/// The section of ERRORS.md on a word that a verdict of `datum assembly` begins with.
fn verdict(word: &str) -> Option<&'static str> {
    let known = ["NO-ORDER", "INDETERMINATE"];
    let known = known.iter().any(|v| v.eq_ignore_ascii_case(word));
    ERRORS.section(word).filter(|_| known)
}

/// `command`: the command line, for `datum help build`.
pub(crate) fn run(topic: &[String], all: bool, mut command: clap::Command) -> ExitCode {
    let [first, rest @ ..] = topic else {
        print!("{}", command.render_help());
        println!(
            "\n`datum help <name>` also knows every builtin (`cylinder`; all of them with their signatures: `builtins`), \
             every\nerror code (`E0422`), the sections of the language reference (`9.6`), the verdicts `NO-ORDER` and \
             `INDETERMINATE`,\ntwo short guides (`quickstart`, `mechanisms`) and the `records` of `datum assembly --json`."
        );
        return ExitCode::SUCCESS;
    };
    let mut said = false;
    if let Some((_, guide)) = GUIDES.iter().find(|(name, _)| name == first) {
        print!("{guide}");
        return ExitCode::SUCCESS;
    }
    if first == RECORDS.0 {
        print!("{}", unlinked(CLI.section(RECORDS.1).unwrap_or_default()));
        return ExitCode::SUCCESS;
    }
    if first == BUILTINS {
        print!("{}", builtins());
        return ExitCode::SUCCESS;
    }
    // `datum help calibrate record`.
    command.build();
    let mut sub = command.find_subcommand(first).filter(|c| !c.is_hide_set());
    for word in rest {
        sub = sub.and_then(|c| c.find_subcommand(word));
    }
    if let Some(sub) = sub {
        print!("{}", sub.clone().render_long_help());
        said = true;
    }
    let word = topic.join(" ");
    let upper = word.to_uppercase();
    let name = if is_code(&upper) { &upper } else { &word };
    let wanted = name.trim_start_matches('§').trim();
    let found = if wanted.is_empty() {
        None
    } else if let Some(section) = (LANGUAGE.section(wanted)).or_else(|| verdict(wanted)) {
        Some(section_shown(section, all))
    } else {
        about(wanted, all)
    };
    if let Some(found) = found {
        if said {
            println!();
        }
        print!("{found}");
        said = true;
    }
    if said {
        return ExitCode::SUCCESS;
    }
    let near = close_to(&word);
    report::error(format_args!("the manuals have nothing on `{word}`"));
    if !near.is_empty() {
        eprintln!("close to it: {}", near.join(", "));
    }
    eprintln!("For joints and how to join parts, see `datum help mechanisms`.");
    ExitCode::from(2)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every name the type checker knows as a builtin: whichever of the words quoted in its
    /// source it says yes to.
    fn reserved() -> Vec<&'static str> {
        let source = include_str!("../../datum-core/src/typeck.rs");
        let mut names: Vec<&str> = source
            .split('"')
            .filter(|w| {
                !w.is_empty()
                    && w.bytes()
                        .all(|b| b.is_ascii_lowercase() || b == b'_' || b.is_ascii_digit())
            })
            .filter(|w| {
                datum_core::typeck::is_builtin_name(w) || datum_core::typeck::is_yielding_builtin(w)
            })
            .collect();
        names.sort_unstable();
        names.dedup();
        names
    }

    #[test]
    fn every_builtin_has_an_entry_of_its_own() {
        let names = reserved();
        assert!(names.len() > 120, "{}", names.len());
        let without: Vec<&str> = names
            .into_iter()
            .filter(|name| !passages(name).iter().any(|(_, defines)| *defines))
            .collect();
        assert!(without.is_empty(), "only mentioned: {without:?}");
    }

    // Value: protects=`datum help builtins` is complete and short enough to be read at the start of a task; fails_when=a builtin of the compiler has no row with its signature in LANGUAGE.md, a name stands under two sections, or the list grows past 8 KB; why_new=to find a builtin whose name one does not know, one had to search 390 KB; seam=none; no_claim=that the signatures are right
    #[test]
    fn the_list_of_builtins_is_complete_and_short() {
        let list = builtins();
        let mut under = "";
        let mut listed: Vec<(&str, &str)> = Vec::new();
        for line in list.lines().skip(1) {
            if !section_number(line).is_empty() {
                under = line;
            } else if !line.is_empty() {
                listed.push((head(line), under));
            }
        }
        listed.sort_unstable();
        listed.dedup();
        for pair in listed.windows(2) {
            assert_ne!(pair[0].0, pair[1].0, "{pair:?}");
        }
        let without: Vec<&str> = reserved()
            .into_iter()
            // `turning(…)` stands in the signature of `screw`, its only place.
            .filter(|name| *name != "turning" && !listed.iter().any(|(listed, _)| listed == name))
            .collect();
        assert!(without.is_empty(), "in no table: {without:?}");
        assert!(list.len() < 8000, "{} bytes", list.len());
        for line in [
            "cylinder(diameter, height, axis) -> Solid",
            "ride(track, path, links, phase[, tensioner][, wheels])",
            "panel_mount(hole, part[, nut])",
            "text_width(content, height[, stroke: | font:]) -> Length",
            "cap_screw(size, length)",
        ] {
            assert!(list.lines().any(|l| l == line), "{line}\n{list}");
        }
    }

    #[test]
    fn an_answer_stays_short() {
        for name in reserved() {
            let text = about(name, false).expect(name);
            assert!(text.len() < 3 * ENOUGH, "{name}: {} bytes", text.len());
            assert!(
                about(name, true).expect(name).len() >= text.len() / 2,
                "{name}"
            );
        }
    }

    #[test]
    fn a_name_that_only_an_example_has_is_shown_once() {
        // The functions the examples declare: some stand in a single program.
        let declared = (LANGUAGE.text.split("\nfn ").skip(1))
            .filter_map(|rest| rest.split('(').next())
            .filter(|name| name.bytes().all(|b| b.is_ascii_lowercase() || b == b'_'));
        for name in declared.take(40) {
            for all in [false, true] {
                let text = about(name, all).expect(name);
                let passages = passages(name).len();
                assert!(text.lines().count() >= passages.min(2), "{name}: {text}");
            }
        }
    }

    #[test]
    fn every_documented_code_has_an_entry() {
        let mut codes: Vec<&str> = ERRORS
            .text
            .split(|c: char| !c.is_ascii_alphanumeric())
            .filter(|w| is_code(w))
            .collect();
        codes.sort_unstable();
        codes.dedup();
        assert!(codes.len() > 300, "{}", codes.len());
        for code in codes {
            assert!(about(code, false).is_some(), "{code}");
        }
    }

    #[test]
    fn a_signature_comes_first_and_links_are_gone() {
        let text = about("compression_spring", false).unwrap();
        assert!(
            text.starts_with(
                "LANGUAGE.md: 8.1 Geometry builders\n  `compression_spring(d, D, L0, n, wire)` | "
            ),
            "{text}"
        );
        assert!(!text.contains("]("), "{text}");
        // `box(x, y, z)` heads a row in the table of face names too.
        let text = about("box", false).unwrap();
        assert!(
            text.contains("| `(Length, Length, Length)` | `Solid`"),
            "{text}"
        );
    }

    // Value: protects=whoever looks up a connector reads what holds a part with it, and what does not; fails_when=a connector of the table in section 9 has no such words in its answer, or is not in this list; why_new=`rail` and `slide` were answered with one row that named no stop; seam=none; no_claim=that the words are true (cli_retention_proofs.rs).
    #[test]
    fn a_connector_says_what_holds_the_part() {
        let says = [
            ("attach", "fixed to a part"),
            ("bayonet", "LOCKED by a twist"),
            ("bolt", "a part is held by two"),
            ("connect", "by itself it leaves the part loose"),
            ("couple", "it holds nothing"),
            ("gear_drive", "it holds nothing"),
            ("glue", "removes all 6 DOF"),
            ("joint", "unable to come apart"),
            ("nest", "lift-out and spin must be PROVEN retained"),
            ("panel_mount", "removes all 6 DOF"),
            ("pivot", "must stop the hub on BOTH sides"),
            ("place", "joins nothing"),
            ("rack_drive", "it holds nothing"),
            ("rail", "must stop the carriage at BOTH ends"),
            ("rail_along", "a stop at BOTH open ends"),
            ("rest", "**Held** by its weight"),
            ("ride", "the track holds the links"),
            ("screw", "removes all 6 DOF"),
            ("slide", "must stop the carriage at BOTH ends"),
            ("spring", "holds nothing"),
        ];
        let mut rows: Vec<&str> = (LANGUAGE.blocks().iter())
            .filter(|b| b.kind == Kind::Row && b.section == "9. Contracts and connectors")
            .flat_map(Block::subjects)
            .filter(|name| {
                ![
                    "Form",
                    "always",
                    "ensure",
                    "obligation",
                    "provide",
                    "require",
                ]
                .contains(name)
            })
            .collect();
        rows.sort_unstable();
        rows.dedup();
        assert_eq!(rows, says.map(|(name, _)| name));
        for (name, words) in says {
            let text = about(name, false).unwrap();
            let flat = text.split_whitespace().collect::<Vec<_>>().join(" ");
            assert!(flat.contains(words), "{name}: {text}");
        }
    }

    // Value: protects=what the design of a machine needs most is an answer that is read whole; fails_when=an answer grows past 1 200 bytes, or has no example; why_new=answers of 5 KB were cut off by their readers; seam=none; no_claim=that the example compiles (cli_guides.rs).
    #[test]
    fn the_words_of_a_machine_are_answered_shortly_and_with_an_example() {
        for name in [
            "backtrack",
            "clearance",
            "couple",
            "drive_force",
            "drive_torque",
            "frame_angle",
            "load",
            "pivot",
            "point_distance",
            "rail",
            "reference",
            "slide",
        ] {
            let text = about(name, false).unwrap();
            assert!(text.len() <= 1200, "{name}: {} bytes\n{text}", text.len());
            assert!(text.matches(&format!("{name}(")).count() >= 2, "{text}");
        }
    }

    #[test]
    fn a_word_in_a_table_is_no_definition() {
        // `| assembly | the collar withdraws … |` stands in the table of the locked snaps.
        let text = about("assembly", false).unwrap();
        assert!(
            text.lines().nth(1).unwrap().starts_with("  `assembly("),
            "{text}"
        );
    }

    #[test]
    fn a_section_ends_before_the_next_of_its_level() {
        let springs = LANGUAGE.section("9.6").unwrap();
        assert!(springs.starts_with("### 9.6 Springs\n"));
        assert!(springs.contains("#### General spring kinds"));
        assert!(!springs.contains("## 10. Standard"));
        assert!(LANGUAGE.section("99").is_none());
        let by_title = LANGUAGE.section("settled poses, stops and loads").unwrap();
        assert!(springs.contains(by_title));
        // `# separator = ";"` in an example is a comment, no heading.
        assert!(LANGUAGE
            .section("7.5")
            .unwrap()
            .contains("[partlist.creator]"));
    }

    #[test]
    fn a_long_section_is_its_beginning_and_a_list() {
        let shown = |number: &str, all| {
            let text = LANGUAGE.section(number).unwrap();
            section_shown(text, all)
        };
        let nine = shown("9", false);
        assert!(nine.len() < SECTION, "{}", nine.len());
        assert!(nine.contains("\n  9.6 Springs\n"), "{nine}");
        let title = "9.3 Retained joints — `ball_joint`, `hinge_joint`, `joint`";
        assert!(shown(title, false).ends_with(": datum help 9.3 --all\n"));
        assert!(shown("9", true).len() > 10 * SECTION);
        // Short enough to be whole.
        assert!(!shown("7.2", false).contains("--all"));
    }

    #[test]
    fn both_manuals_show_the_library_and_how_to_find_joint_help() {
        for manual in [LANGUAGE.text, AUTHORING.text] {
            for example in [
                "fn turning(a: Face, b: Face)",
                "import \"std/links\";",
                "datum help std/links",
                "datum help links::hinge_pin",
                "datum help pin slot",
                "datum help mechanisms",
            ] {
                assert!(manual.contains(example), "{example}");
            }
        }
    }

    #[test]
    fn bundled_functions_are_shown_with_their_comments() {
        for name in ["std/links", "links::hinge_pin"] {
            let text = about(name, false).expect(name);
            assert!(text.contains("Both interfaces need locators."), "{text}");
            assert!(text.contains("pub fn hinge_pin(axle: Face, hub: Face, lo: Angle, hi: Angle)"));
            assert!(text.contains("pivot(axle, hub, lo, hi);"));
        }
        let more = "/// First.\npub fn one() {}\nfn hidden() {}\n/// Second.\npub fn two() {}";
        assert_eq!(
            library_help(more, Some("two")).as_deref(),
            Some("/// Second.\npub fn two() {}\n")
        );
        assert!(library_help(more, Some("hidden")).is_none());
        assert!(!library_help(more, None)
            .expect("functions")
            .contains("hidden"));
    }

    #[test]
    fn a_wrong_word_leads_to_the_right_one() {
        assert_eq!(close_to("compresion_spring")[0], "`compression_spring`");
        assert_eq!(close_to("rounded_rect")[0], "`rounded_rect_profile`");
        assert!(about("no_such_builtin", false).is_none());
    }
}
