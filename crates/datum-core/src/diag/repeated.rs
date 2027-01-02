//! Diagnostics that say the same about several places, for [`super::Style::Plain`]: the first one
//! is written in full, each further one as a line with its place and what it says otherwise.

use std::collections::BTreeMap;

use super::{Diagnostic, SourceMap};

/// Stands for a quoted name in a wording, and `#` for a number.
const NAME: &str = "`_`";

/// Units that messages write apart from their number.
const UNITS: &[&str] = &[
    "mm", "mm²", "mm³", "deg", "rad", "N", "N·mm", "N/mm", "MPa", "g", "s", "%",
];

/// A word of a message. A quoted name is one word whatever is in it, and so is a list of them.
struct Word<'a> {
    text: &'a str,
    /// The text without what may be different in the same wording.
    wording: String,
}

/// Diagnostics of one code, one severity and one wording, that of their labels included.
#[derive(Default)]
pub(super) struct Group<'a> {
    /// Each with the words of its message.
    members: Vec<(&'a Diagnostic, Vec<Word<'a>>)>,
}

/// The groups in the order of their first members, the members in the order given.
pub(super) fn groups<'a>(diags: &[&'a Diagnostic]) -> Vec<Group<'a>> {
    let mut groups: Vec<Group> = Vec::new();
    let mut known = BTreeMap::new();
    for &d in diags {
        let said = words(&d.message);
        let labels: Vec<Vec<String>> = d
            .labels
            .iter()
            .map(|l| wording(&words(&l.message)))
            .collect();
        let key = (d.code.as_deref(), d.severity, wording(&said), labels);
        let at = *known.entry(key).or_insert(groups.len());
        if at == groups.len() {
            groups.push(Group::default());
        }
        groups[at].members.push((d, said));
    }
    groups
}

impl Group<'_> {
    pub(super) fn plain(&self, map: &SourceMap) -> String {
        let Some(((first, said), again)) = self.members.split_first() else {
            return String::new();
        };
        // What is not the same in all of them is told of each, so no line has to be read together
        // with another one than the first.
        let varies: Vec<bool> = (0..said.len())
            .map(|i| again.iter().any(|(_, w)| w[i].text != said[i].text))
            .collect();
        let labels: Vec<bool> = (0..first.labels.len())
            .map(|i| again.iter().any(|(d, _)| d.labels[i] != first.labels[i]))
            .collect();
        let mut out = first.plain(map);
        for (d, words) in again {
            if d.span == first.span
                && d.message != first.message
                && d.code.as_deref().is_some_and(|code| code.starts_with('D'))
            {
                out += &d.plain(map);
                continue;
            }
            out += &d.plain_again(map, &excerpt(words, &varies), &labels);
        }
        out
    }
}

fn wording(words: &[Word]) -> Vec<String> {
    words.iter().map(|w| w.wording.clone()).collect()
}

fn words(text: &str) -> Vec<Word<'_>> {
    let mut words: Vec<(usize, Word)> = Vec::new();
    let mut at = 0;
    while let Some(blank) = text[at..].find(|c: char| !c.is_whitespace()) {
        let start = at + blank;
        let (long, wording) = word(&text[start..]);
        at = start + long;
        if let Some((from, last)) = words.last_mut() {
            let before = last.wording.strip_suffix(',');
            if let Some(before) = before.and_then(|b| b.strip_suffix(NAME)) {
                if wording.starts_with(NAME) {
                    last.wording = format!("{before}{wording}");
                    last.text = &text[*from..at];
                    continue;
                }
            }
        }
        let text = &text[start..at];
        words.push((start, Word { text, wording }));
    }
    words.into_iter().map(|(_, word)| word).collect()
}

/// The length of the word that `text` starts with, and its wording.
fn word(text: &str) -> (usize, String) {
    let mut wording = String::new();
    let mut rest = text;
    while let Some(c) = rest.chars().next().filter(|c| !c.is_whitespace()) {
        let long = if let Some(long) = quoted(rest) {
            wording += NAME;
            long
        } else if let Some(long) = number(rest, wording.chars().next_back()) {
            wording.push('#');
            long
        } else {
            wording.push(c);
            c.len_utf8()
        };
        rest = &rest[long..];
    }
    (text.len() - rest.len(), wording)
}

/// The length of the quoted name that `text` starts with.
fn quoted(text: &str) -> Option<usize> {
    let open = text.chars().next()?;
    let close = match open {
        '`' => '`',
        '"' => '"',
        '«' => '»',
        _ => return None,
    };
    let name = text[open.len_utf8()..].find(close)?;
    Some(open.len_utf8() + name + close.len_utf8())
}

/// The length of the number that `text` starts with: `-12.5e-3`. In `3-4` and `part-2` the `-`
/// belongs to what stands `before` it.
fn number(text: &str, before: Option<char>) -> Option<usize> {
    let digits = |from: usize| {
        let rest = text.get(from..).unwrap_or_default();
        rest.bytes().take_while(u8::is_ascii_digit).count()
    };
    let joins = before.is_some_and(|c| c.is_alphanumeric() || c == '#' || c == '`');
    let from = usize::from(text.starts_with('-') && !joins);
    let mut end = from + digits(from);
    if end == from {
        return None;
    }
    if text[end..].starts_with('.') && digits(end + 1) > 0 {
        end += 1 + digits(end + 1);
    }
    if text[end..].starts_with('e') {
        let power = end + 1 + usize::from(text[end + 1..].starts_with(['-', '+']));
        if digits(power) > 0 {
            end = power + digits(power);
        }
    }
    Some(end)
}

/// The words that vary, each with the word before it, or the one after it for a number that has
/// none, and a number with its unit: `has 4, centre (0.5, 2) mm, radius 4 mm`.
fn excerpt(words: &[Word], varies: &[bool]) -> String {
    let ends = |w: &Word| w.text.ends_with([',', '.', ';', ':', '—']);
    let mut shown = varies.to_vec();
    for i in (0..words.len()).filter(|&i| varies[i]) {
        let before = i.checked_sub(1).filter(|&b| !ends(&words[b]));
        if let Some(before) = before {
            shown[before] = true;
        }
        let is_number = words[i].wording.trim_matches(['(', ')']) == "#";
        if let Some(after) = words.get(i + 1).filter(|_| is_number) {
            shown[i + 1] |= before.is_none() || UNITS.contains(&bare(after.text));
        }
    }
    let shown: Vec<(usize, &Word)> = (words.iter().enumerate())
        .filter(|(i, _)| shown[*i])
        .collect();
    let runs = shown.chunk_by(|(a, _), (b, _)| a + 1 == *b).map(|run| {
        let run: Vec<&str> = run.iter().map(|(_, w)| w.text).collect();
        bare(&run.join(" ")).to_string()
    });
    runs.collect::<Vec<_>>().join(", ")
}

/// Without the punctuation and the brackets that a piece of a sentence has at its ends.
fn bare(piece: &str) -> &str {
    let mut text = piece;
    loop {
        let mut less = text.trim_end_matches([',', '.', ';', ':']);
        if let Some(inside) = less.strip_prefix('(') {
            match closing(inside) {
                None => less = inside,
                Some(end) if end + 1 == inside.len() => less = &inside[..end],
                Some(_) => {}
            }
        } else if less.matches('(').count() < less.matches(')').count() {
            less = less.strip_suffix(')').unwrap_or(less);
        }
        if less == text {
            return text;
        }
        text = less;
    }
}

/// Where the bracket ends whose `inside` follows.
fn closing(inside: &str) -> Option<usize> {
    let mut open = 1;
    inside
        .char_indices()
        .find(|(_, c)| {
            open += i32::from(*c == '(') - i32::from(*c == ')');
            open == 0
        })
        .map(|(at, _)| at)
}

#[cfg(test)]
mod tests {
    use super::super::{render_all, render_all_mapped, Label, SourceFile, Style};
    use super::*;
    use crate::span::Span;

    const SOURCE: &str = "let a = ring(4mm);\nlet b = ring(5mm);\nlet c = ring(6mm);\n";

    /// Where the `ring(…)` of a line stands: columns 9 to 18.
    fn ring(line: usize) -> Span {
        let start = SOURCE.lines().take(line - 1).map(|l| l.len() + 1);
        let start = start.sum::<usize>() + 8;
        Span::new(start, start + 9)
    }

    fn shown(diags: &[Diagnostic]) -> String {
        render_all(diags, "t.datum", SOURCE, Style::Plain)
    }

    fn warning(line: usize, message: &str) -> Diagnostic {
        Diagnostic::warning(message, ring(line)).with_code("W0001")
    }

    #[test]
    fn distinct_measurements_of_one_obligation_are_reported_in_full() {
        let measured = |force| {
            Diagnostic::note(
                format!("measured spring force {force}N satisfies required >= 5N"),
                ring(1),
            )
            .with_code("D0003")
        };
        let poses = [measured(10), measured(20)];
        assert_eq!(
            shown(&poses),
            poses
                .iter()
                .map(|d| shown(std::slice::from_ref(d)))
                .collect::<String>()
        );
    }

    #[test]
    fn numbers_that_differ_are_told_with_their_unit_and_the_word_before() {
        let said = |n, x, y, r| {
            format!(
                "it has {n} corners on a circle (centre ({x}, {y}) mm, radius {r} mm). Use an arc"
            )
        };
        let found = [
            warning(1, &said("25", "-1.5", "45.3", "18")),
            warning(2, &said("4", "0", "232.3", "4.5")),
        ];
        assert_eq!(
            shown(&found),
            "[W0001] Warning: it has 25 corners on a circle (centre (-1.5, 45.3) mm, radius 18 mm). \
             Use an arc\n  \
               at t.datum:1:9-18\n    \
                 1 | let a = ring(4mm);\n\
             [W0001] Warning again at t.datum:2:9-18: \
             has 4, centre (0, 232.3) mm, radius 4.5 mm\n"
        );
    }

    // The third one is like the first: were nothing said about it, it would read like the second.
    #[test]
    fn names_that_differ_are_told_of_every_further_one() {
        let said =
            |name, fields| format!("`{name}` reads `c: Cfg` of lib (fields {fields}): unset");
        let found = [
            warning(1, &said("lib::f", "`a`, `b`")),
            warning(2, &said("lib::g", "`a`, `b`, `depth 2`")),
            warning(3, &said("lib::f", "`a`, `b`")),
        ];
        assert_eq!(
            shown(&found),
            "[W0001] Warning: `lib::f` reads `c: Cfg` of lib (fields `a`, `b`): unset\n  \
               at t.datum:1:9-18\n    \
                 1 | let a = ring(4mm);\n\
             [W0001] Warning again at t.datum:2:9-18: `lib::g`, fields `a`, `b`, `depth 2`\n\
             [W0001] Warning again at t.datum:3:9-18: `lib::f`, fields `a`, `b`\n"
        );
    }

    #[test]
    fn the_same_message_is_told_by_its_places() {
        let found = [3, 1, 2].map(|line| warning(line, "never joined: `joint(a, b)`"));
        assert_eq!(
            shown(&found),
            "[W0001] Warning: never joined: `joint(a, b)`\n  \
               at t.datum:1:9-18\n    \
                 1 | let a = ring(4mm);\n\
             [W0001] Warning again at t.datum:2:9-18\n\
             [W0001] Warning again at t.datum:3:9-18\n"
        );
    }

    #[test]
    fn labels_are_told_again_only_where_they_differ() {
        let labelled = |line, other, size| {
            warning(line, "it prints lying")
                .with_label(Label::new(ring(1), "the setting"))
                .with_label(Label::new(
                    ring(other),
                    format!("lying in this part of {size}"),
                ))
        };
        let found = [
            labelled(1, 2, "4mm"),
            labelled(2, 3, "4mm"),
            labelled(3, 3, "5mm"),
        ];
        assert_eq!(
            shown(&found),
            "[W0001] Warning: it prints lying\n  \
               at t.datum:1:9-18\n    \
                 1 | let a = ring(4mm);\n  \
               at t.datum:1:9-18: the setting\n  \
               at t.datum:2:9-18: lying in this part of 4mm\n    \
                 2 | let b = ring(5mm);\n\
             [W0001] Warning again at t.datum:2:9-18\n  \
               at t.datum:3:9-18: lying in this part of 4mm\n\
             [W0001] Warning again at t.datum:3:9-18\n  \
               at t.datum:3:9-18: lying in this part of 5mm\n"
        );
    }

    #[test]
    fn each_error_shows_its_source_and_a_warning_between_them_stands_after_them() {
        let unknown = |line, name| {
            Diagnostic::error(format!("unknown name `{name}`"), ring(line))
                .with_code("E0100")
                .with_label(Label::new(ring(1), "known here"))
        };
        let found = [
            unknown(1, "x"),
            warning(2, "thin: 5mm"),
            unknown(2, "y"),
            warning(3, "thin: 6mm"),
            unknown(3, "x"),
        ];
        assert_eq!(
            shown(&found),
            "[E0100] Error: unknown name `x`\n  \
               at t.datum:1:9-18\n    \
                 1 | let a = ring(4mm);\n  \
               at t.datum:1:9-18: known here\n\
             [E0100] Error again at t.datum:2:9-18: name `y`\n    \
                 2 | let b = ring(5mm);\n  \
               at t.datum:1:9-18: known here\n    \
                 1 | let a = ring(4mm);\n\
             [E0100] Error again at t.datum:3:9-18: name `x`\n    \
                 3 | let c = ring(6mm);\n  \
               at t.datum:1:9-18: known here\n    \
                 1 | let a = ring(4mm);\n\
             [W0001] Warning: thin: 5mm\n  \
               at t.datum:2:9-18\n    \
                 2 | let b = ring(5mm);\n\
             [W0001] Warning again at t.datum:3:9-18: 6mm\n"
        );
    }

    #[test]
    fn a_further_one_names_the_file_it_is_in() {
        let files = [("a.datum", 0), ("lib/b.datum", 19), ("lib/c.datum", 38)];
        let files = files.map(|(path, start)| SourceFile {
            bundled: false,
            path: path.into(),
            start,
            len: 18,
        });
        let map = SourceMap::new("a.datum", SOURCE, files.into());
        let found = [1, 2, 3].map(|line| warning(line, "thin"));
        assert_eq!(
            render_all_mapped(&found, &map, Style::Plain),
            "[W0001] Warning: thin\n  \
               at a.datum:1:9-18\n    \
                 1 | let a = ring(4mm);\n\
             [W0001] Warning again at lib/b.datum:1:9-18\n\
             [W0001] Warning again at lib/c.datum:1:9-18\n"
        );
    }

    #[test]
    fn what_has_no_place_names_its_file_again() {
        let about = |n| Diagnostic::error(format!("{n} parts have no name"), Span::new(0, 0));
        assert_eq!(
            shown(&[about(2), about(3)]),
            "Error: 2 parts have no name\n  in t.datum\n\
             Error again in t.datum: 3 parts\n"
        );
    }

    #[test]
    fn what_is_not_the_same_wording_is_written_in_full() {
        let label = |message: &str| Label::new(ring(3), message);
        let found = [
            warning(1, "thin: 5mm"),
            warning(1, "thin: 5deg"),
            warning(1, "thin: 5mm at `a`"),
            warning(1, "thin: 5mm").with_code("W0002"),
            Diagnostic::note("thin: 5mm", ring(1)).with_code("W0001"),
            warning(1, "thin: 5mm").with_label(label("here")),
            warning(1, "thin: 5mm").with_label(label("there")),
        ];
        let lines = |text: String| {
            let mut lines: Vec<String> = text.lines().map(String::from).collect();
            lines.sort();
            lines
        };
        let single = found.iter().map(|d| shown(std::slice::from_ref(d)));
        assert_eq!(lines(shown(&found)), lines(single.collect()));
    }

    #[test]
    fn only_the_plain_style_puts_them_together() {
        let found = [1, 2].map(|line| warning(line, "thin"));
        for style in [Style::Colour, Style::Drawn] {
            let single = |d| render_all(std::slice::from_ref(d), "t.datum", SOURCE, style);
            let all = render_all(&found, "t.datum", SOURCE, style);
            assert_eq!(all, found.iter().map(single).collect::<String>());
        }
    }

    #[test]
    fn a_wording_has_no_numbers_and_no_names() {
        for (text, expected) in [
            ("-1.5mm, 2e-7 (-3)", "#mm, # (#)"),
            ("3-4 part-2 M8x40 2.", "#-# part-# M#x# #."),
            ("`a b`: «c 3» \"d\", x", "`_`: `_` `_`, x"),
            ("of `a`, `b`, «c»; `d`", "of `_`; `_`"),
            ("`a`,`b` open `c", "`_`,`_` open `c"),
            ("5 e 6exit 7e", "# e #exit #e"),
        ] {
            assert_eq!(wording(&words(text)).join(" "), expected, "{text}");
        }
    }
}
