//! What a command says, in the form its reader needs. Everything `check`, `build`, `verify`,
//! `assembly` and `export` report goes through here, and the diagnostics of every command.
//!
//! - WHO reads it is found out, never asked: carets, boxes and colour are for a person at a
//!   terminal ([`style_for`]); a program, a log or an agent gets the same facts as plain lines.
//! - `--brief`: datum's own checks that passed are counted instead of listed, and the
//!   instructions for putting the machine together are left out. What failed, what could not be
//!   measured, every warning and every requirement of the design stay.
//! - `--json`: one JSON object per line on stdout, the last one `{"kind":"result","exit":N}`.
//! - A call from Python prints nothing: it hears what was found ([`hear`]).

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::fmt::Display;
use std::io::{ErrorKind, IsTerminal as _, Write};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, OnceLock};

use datum_core::basis::{Basis, OpenKind, OpenPoint};
use datum_core::diag::{in_source_order, render_all_mapped, Diagnostic, Severity, SourceMap};
use datum_core::discharge::Status;
use datum_core::insertion::InsertionOrder;
use datum_core::pipeline::CompileResult;
use datum_core::Span;
use is_ai_agent::{Detector, EnvSource};
use serde_json::{json, Value};

pub use datum_core::diag::Style;

/// `--brief` and `--json`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Flags {
    pub proven: bool,
    pub brief: bool,
    pub json: bool,
}

static FLAGS: OnceLock<Flags> = OnceLock::new();

/// The status of a program that `SIGPIPE` ended.
const CLOSED_PIPE: u8 = 128 + 13;

/// Set for `datum mcp`, the viewer and their children.
static SERVES: AtomicBool = AtomicBool::new(false);

/// This process serves: it does not end because a reader of its log or of its first lines goes
/// away. A line that cannot be written is dropped ([`to_stdout`], [`to_stderr`]).
pub fn serves() {
    SERVES.store(true, Ordering::Relaxed);
}

/// A reader that closes the pipe (`datum help export | head`) ends a command that prints an answer
/// without a word, with the status of [`CLOSED_PIPE`]. (Not the signal itself: a server must outlive
/// a child that closes its input.) `println!` panics then; this is the one place that says otherwise.
pub fn end_quietly_on_a_closed_pipe() {
    let other = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let said = info.payload().downcast_ref::<String>();
        let closed = |s: &String| s.starts_with("failed printing to ") && s.contains("Broken pipe");
        if !SERVES.load(Ordering::Relaxed) && said.is_some_and(closed) {
            std::process::exit(CLOSED_PIPE.into());
        }
        other(info);
    }));
}

/// `text` on stdout, for what a server may print, too.
pub fn to_stdout(text: impl Display) {
    written("stdout", write!(std::io::stdout().lock(), "{text}"));
}

/// The same on stderr.
pub fn to_stderr(text: impl Display) {
    if heard() {
        return told(text);
    }
    written("stderr", write!(std::io::stderr().lock(), "{text}"));
}

fn written(stream: &str, result: std::io::Result<()>) {
    if let Err(e) = result {
        // As `print!` says it, so the hook above ends a command quietly.
        assert!(
            SERVES.load(Ordering::Relaxed),
            "failed printing to {stream}: {e}"
        );
    }
}

/// An answer written by hand, whole. `Err`: the status to end with and what to say, nothing for a
/// reader that closed the pipe.
pub fn answer(to: &mut impl Write, bytes: &[u8]) -> Result<(), (u8, String)> {
    to.write_all(bytes).map_err(|e| match e.kind() {
        ErrorKind::BrokenPipe => (CLOSED_PIPE, String::new()),
        _ => (2, format!("cannot write to stdout: {e}")),
    })
}

/// Once, at the start of the command.
pub fn set(flags: Flags) {
    let _ = FLAGS.set(flags);
}

fn flags() -> Flags {
    if heard() {
        return Flags::default();
    }
    FLAGS.get().copied().unwrap_or_default()
}

static OPEN: Mutex<Vec<OpenPoint>> = Mutex::new(Vec::new());
thread_local! {
    static HEARD: RefCell<Option<Heard>> = const { RefCell::new(None) };
}

#[derive(Default)]
struct Heard {
    text: String,
    open: Vec<OpenPoint>,
}

/// Run `f` and hear what it finds against the design, as plain text, instead of printing it: the
/// diagnostics but for the notes, warnings, errors, and every check that did not pass. (What other
/// threads say is printed.)
pub fn hear<R>(f: impl FnOnce() -> R) -> (R, String) {
    /// Also after a panic.
    struct Before(Option<Heard>);
    impl Drop for Before {
        fn drop(&mut self) {
            HEARD.set(self.0.take());
        }
    }
    let before = Before(HEARD.replace(Some(Heard::default())));
    let result = f();
    let Heard { mut text, open } = HEARD.take().unwrap_or_default();
    for point in open {
        if !text.is_empty() && !text.ends_with('\n') {
            text.push('\n');
        }
        text.push_str(&point.line());
        text.push('\n');
    }
    drop(before);
    (result, text)
}

/// Whether [`hear`] listens on this thread.
pub fn heard() -> bool {
    HEARD.with_borrow(Option::is_some)
}

fn told(text: impl Display) {
    let text = text.to_string();
    HEARD.with_borrow_mut(|said| said.get_or_insert_default().text.push_str(&text));
}

/// Whether the command or project requires proof.
pub fn proven(project: Option<&datum_core::naming::LoadedProject>) -> bool {
    flags().proven
        || project
            .and_then(|p| p.spec.as_ref())
            .is_some_and(|s| s.proven)
}

pub fn brief() -> bool {
    flags().brief
}

/// How diagnostics look on this run's stderr.
pub fn style() -> Style {
    if heard() {
        return Style::Plain;
    }
    static STYLE: OnceLock<Style> = OnceLock::new();
    *STYLE.get_or_init(|| {
        style_for(
            std::io::stderr().is_terminal(),
            &Detector::process(),
            |name| std::env::var_os(name).map(|v| v.to_string_lossy().into_owned()),
        )
    })
}

/// A drawing is for a person at a terminal. An agent may sit at one too (some run their commands
/// in a pseudo-terminal): its tool says so in the environment, without anybody setting it up.
fn style_for<E: EnvSource, F: Fn(&str) -> bool>(
    terminal: bool,
    agent: &Detector<E, F>,
    env: impl Fn(&str) -> Option<String>,
) -> Style {
    if !terminal || agent.is_ai_agent() || env("TERM").as_deref() == Some("dumb") {
        Style::Plain
    } else if env("NO_COLOR").is_some_and(|v| !v.is_empty()) {
        Style::Drawn
    } else {
        Style::Colour
    }
}

/// Everything here that changes what the same report looks like (part of the verdict cache's
/// key: it stores what was printed).
pub fn form() -> String {
    format!("{:?} {:?}", style(), flags())
}

fn object(value: Value) {
    println!("{value}");
}

/// Whether this run prints records for a program (`--json`).
pub fn json() -> bool {
    flags().json
}

/// A record of numbers, for `--json` alone: `at` is its place in the source.
pub fn record(kind: &str, at: Option<(&SourceMap, Span)>, mut value: Value) {
    if !json() {
        return;
    }
    value["kind"] = kind.into();
    if let (Some((source, span)), Some(fields)) = (at, value.as_object_mut()) {
        if let Value::Object(place) = place(source, span) {
            for (field, of) in place {
                debug_assert!(!fields.contains_key(&field), "`{field}` is the place's");
                fields.insert(field, of);
            }
        }
    }
    object(value);
}

fn place(source: &SourceMap, span: Span) -> Value {
    let p = source.place(span);
    json!({
        "file": p.file,
        "line": p.line,
        "column": p.column,
        "end_line": p.end_line,
        "end_column": p.end_column,
    })
}

/// A headline, a sum or a result, on stdout.
pub fn line(text: impl Display) {
    if heard() {
        return;
    }
    if flags().json {
        object(json!({ "kind": "line", "text": text.to_string() }));
    } else {
        println!("{text}");
    }
}

/// Several such lines, ready to print.
pub fn text(text: &str) {
    text.lines().for_each(line);
}

/// `error: …` on stderr: why the command ends the way it does.
pub fn error(text: impl Display) {
    aside("error", text);
}

/// [`error`] for a message that comes with its `error: ` or its code.
pub fn failed(message: &str) {
    if flags().json {
        error(message.strip_prefix("error: ").unwrap_or(message));
    } else {
        to_stderr(format_args!("{message}\n"));
    }
}

/// `warning: …` on stderr.
pub fn warning(text: impl Display) {
    aside("warning", text);
}

/// `note: …` on stderr in every form: about the run (what a cache did), not about the design.
pub fn note(text: impl Display) {
    if !heard() {
        to_stderr(format_args!("note: {text}\n"));
    }
}

/// `[E0477] text` or `[E0477] Error: text` → its code and the text.
fn coded(text: &str) -> (Option<&str>, &str) {
    let code = text.strip_prefix('[').and_then(|t| t.split_once("] "));
    match code.filter(|(code, _)| is_code(code)) {
        Some((code, text)) => (Some(code), text.strip_prefix("Error: ").unwrap_or(text)),
        None => (None, text),
    }
}

/// Whether it is the name of a diagnostic: `E0422`.
pub fn is_code(word: &str) -> bool {
    let b = word.as_bytes();
    b.len() == 5 && b"EWDN".contains(&b[0]) && b[1..].iter().all(u8::is_ascii_digit)
}

fn aside(level: &str, text: impl Display) {
    if flags().json {
        let text = text.to_string();
        let (code, text) = coded(&text);
        let mut out = json!({ "kind": level, "text": text });
        if let Some(code) = code {
            out["code"] = code.into();
        }
        object(out);
    } else {
        to_stderr(format_args!("{level}: {text}\n"));
    }
}

/// `[E0508] Error: …` on stderr: the invocation is wrong, no place in the source is.
pub fn refused(code: &str, text: impl Display) {
    failed(&format!("[{code}] Error: {text}"));
}

/// Diagnostics on stderr, in source order. Nothing for none.
pub fn diagnostics(all: &[Diagnostic], source: &SourceMap) {
    let shown: Vec<Diagnostic> = all
        .iter()
        .filter(|d| !((flags().brief || heard()) && d.severity == Severity::Note))
        .cloned()
        .collect();
    if flags().json {
        for d in in_source_order(&shown) {
            object(diagnostic_json(d, source));
        }
    } else if !shown.is_empty() {
        to_stderr(render_all_mapped(&shown, source, style()));
    }
}

/// [`diagnostics`] without what an earlier call of this said: one call for each deliverable of a
/// run, and a part that several of them hold is warned about once. (A deliverable replayed from
/// the verdict cache says what it said when it was stored.)
pub fn diagnostics_once(all: &[Diagnostic], source: &SourceMap) {
    static SAID: Mutex<Vec<Diagnostic>> = Mutex::new(Vec::new());
    let mut said = SAID.lock().unwrap_or_else(|p| p.into_inner());
    let new: Vec<Diagnostic> = all.iter().filter(|d| !said.contains(d)).cloned().collect();
    said.extend(new.iter().cloned());
    diagnostics(&new, source);
}

fn diagnostic_json(d: &Diagnostic, source: &SourceMap) -> Value {
    let place = |span: Span| place(source, span);
    let mut out = if d.is_unplaced() {
        json!({ "file": source.place(d.span).file })
    } else {
        place(d.span)
    };
    out["kind"] = "diagnostic".into();
    out["severity"] = d.severity.name().to_lowercase().into();
    out["code"] = d.code.clone().into();
    out["message"] = d.message.clone().into();
    if !d.labels.is_empty() {
        out["labels"] = d
            .labels
            .iter()
            .map(|l| {
                let mut label = place(l.span);
                label["message"] = l.message.clone().into();
                label
            })
            .collect();
    }
    out
}

/// The design was rejected: its diagnostics, how many errors, exit `1`.
pub fn rejected(result: &CompileResult, source: &SourceMap, filename: &str) -> ExitCode {
    diagnostics(&result.diagnostics, source);
    let errors = result
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .count();
    let plural = if errors == 1 { "" } else { "s" };
    error(format_args!(
        "`{filename}` rejected with {errors} error{plural}"
    ));
    ExitCode::FAILURE
}

/// What `--brief` did not show since the last [`omitted`].
#[derive(Default)]
struct Omitted {
    /// How many of each check passed.
    passed: BTreeMap<&'static str, usize>,
    steps: Vec<&'static str>,
}

static OMITTED: Mutex<Option<Omitted>> = Mutex::new(None);

fn omit(what: impl FnOnce(&mut Omitted)) {
    let mut omitted = OMITTED.lock().unwrap_or_else(|p| p.into_inner());
    what(omitted.get_or_insert_with(Omitted::default));
}

/// One of the checks datum makes of its own accord (`what`: which), as `TAG: text`.
pub fn check(what: &'static str, status: Status, tag: &str, text: impl Display) {
    check_on(what, status, tag, text, Basis::Proven);
}

pub fn check_on(what: &'static str, status: Status, tag: &str, text: impl Display, basis: Basis) {
    if flags().brief && status == Status::Pass {
        omit(|o| *o.passed.entry(what).or_default() += 1);
    } else {
        finding_on(what, status, tag, text, basis);
    }
}

/// A verdict that is always listed, passed or not: on something the design itself asks for (an
/// obligation, a motion), or one that says something about the machine (the insertion order).
pub fn finding(what: &str, status: Status, tag: &str, text: impl Display) {
    finding_on(what, status, tag, text, Basis::Proven);
}

pub fn finding_on(what: &str, status: Status, tag: &str, text: impl Display, basis: Basis) {
    if heard() {
        if status != Status::Pass {
            told(format_args!("{tag}: {text}\n"));
        }
    } else if flags().json {
        let mut v = found(what, status, text);
        v["basis"] = basis.name().into();
        object(v);
    } else if basis != Basis::Proven && status == Status::Pass {
        println!("{}: {text}", basis.tag());
    } else {
        println!("{tag}: {text}");
    }
}

fn found(what: &str, status: Status, text: impl Display) -> Value {
    json!({
        "kind": "check",
        "basis": Basis::Proven.name(),
        "check": what,
        "status": status.tag().to_lowercase(),
        "text": text.to_string(),
    })
}

/// The verdict on the order in which the parts go in. For `--json` with the `reason` of one that is none, and what no
/// way was found for: the `part`, how far it comes out of its place (`farthest_mm`, `direction`), and what is
/// `in_the_way` there.
pub fn order(what: &str, order: &InsertionOrder) {
    order_on(what, order, Basis::Proven)
}

pub fn order_on(what: &str, order: &InsertionOrder, basis: Basis) {
    if !flags().json || order.is_ordered() {
        return finding_on(
            what,
            order.status(),
            order.outcome.label(),
            &order.detail,
            basis,
        );
    }
    let mut all = found(what, order.status(), &order.detail);
    all["basis"] = basis.name().into();
    let reason = match (order.proof(), &order.no_way) {
        (Some(proof), _) => proof.reason(),
        _ if order.outcome == datum_core::insertion::OrderOutcome::StatedBlocked => {
            "stated-blocked"
        }
        (_, Some(no_way)) if no_way.limited => "work-limit",
        (_, Some(_)) => "no-way-found",
        _ => "not-measured",
    };
    all["reason"] = reason.into();
    let stuck = order.no_way.iter().flat_map(|n| &n.stuck);
    let stuck = stuck.map(|s| {
        let far = s.farthest;
        json!({
            "part": s.part.name,
            "farthest_mm": far.map(|(mm, _)| mm),
            "direction": far.map(|(_, axis)| axis),
            "in_the_way": s.in_the_way.iter().map(|b| &b.name).collect::<Vec<_>>(),
        })
    });
    let mut stuck = stuck.collect::<Vec<_>>().into_iter();
    // (The first one in the record itself, the others beside it.)
    if let Some(Value::Object(first)) = stuck.next() {
        first.into_iter().for_each(|(name, v)| all[name] = v);
    }
    let others: Vec<Value> = stuck.collect();
    if !others.is_empty() {
        all["others"] = others.into();
    }
    object(all);
}

/// The verdict on a requirement of the design. `on_the_way`: for `--json`, how near its parts come in
/// every motion that moves them.
pub fn requirement(
    result: &datum_core::discharge::ObligationResult,
    text: impl Display,
    on_the_way: Vec<Value>,
    basis: Basis,
) {
    const WHAT: &str = "obligation";
    let status = result.status;
    if !flags().json || (on_the_way.is_empty() && result.computed.is_none()) {
        if result.computed.is_some() && status == Status::Pass && basis != Basis::Proven {
            line(format_args!("obligation {}: {text}", basis.tag()));
        } else {
            finding_on(WHAT, status, status.tag(), text, basis);
        }
        return;
    }
    let mut all = found(WHAT, status, text);
    all["basis"] = crate::requirements::basis_name(result, basis).into();
    if !on_the_way.is_empty() {
        all["on_the_way"] = on_the_way.into();
    }
    if let Some(c) = &result.computed {
        let values: Vec<_> = c.readings.iter().map(|m| {
            let value = m.range.and_then(|[lo,hi]| datum_core::discharge::shown_as_one((lo,hi)));
            json!({"name":m.name, "value":value, "unit":m.metric.unit(), "range":m.range, "note":m.note})
        }).collect();
        all["measurements"] = values.into();
        all["result"] = json!(result.measured);
        all["result_range"] = json!(result.range);
        all["limit_range"] = json!(c.limit_range);
        all["comparison"] = c.op.symbol().into();
        all["limit"] = json!(result.threshold);
        if let Some(point) = &c.open {
            all["open_point"] = point.line().into();
        }
        if let Some((joint, at)) = c.at {
            all["joint"] = joint.into();
            all["at"] = at.into();
        }
    }
    object(all);
}

/// `LOOSE: …` on stderr, a part that nothing holds; `UNPROVEN: …`, one that is not shown to be
/// held, nor to be loose.
pub fn loose(status: Status, text: impl Display) {
    let tag = match status {
        Status::Indeterminate => "UNPROVEN",
        _ => "LOOSE",
    };
    if flags().json {
        finding("loose parts", status, tag, text);
    } else {
        to_stderr(format_args!("{tag}: {text}\n"));
    }
}

/// A table of `rows` proofs, ready to print; `status` is the worst among them. `holds`: what it
/// says about the loads the design asks for, which `--brief` keeps.
pub fn table(what: &'static str, status: Status, rows: usize, table: &str, holds: &[String]) {
    if heard() {
        if status != Status::Pass {
            told(table);
        }
    } else if flags().brief && status == Status::Pass {
        omit(|o| *o.passed.entry(what).or_default() += rows);
        for hold in holds {
            finding(what, status, status.tag(), hold);
        }
    } else if flags().json {
        object(json!({
            "kind": "table",
            "basis": Basis::Proven.name(),
            "check": what,
            "status": status.tag().to_lowercase(),
            "lines": lines(table),
        }));
    } else {
        print!("{table}");
    }
}

/// Instructions for whoever puts the machine together, one step a line.
pub fn steps(title: &'static str, steps: &str, basis: Basis) {
    if heard() {
        return;
    }
    if flags().brief {
        omit(|o| o.steps.push(title));
    } else if flags().json {
        object(
            json!({ "kind": "steps", "title": title, "steps": lines(steps), "basis":basis.name() }),
        );
    } else {
        if basis == Basis::Proven {
            println!("{title}:");
        } else {
            println!("{title} ({}):", basis.tag());
        }
        print!("{steps}");
    }
}

fn lines(text: &str) -> Vec<&str> {
    text.lines().collect()
}

/// Say what `--brief` left out since the last time.
pub fn omitted() {
    let omitted = OMITTED.lock().unwrap_or_else(|p| p.into_inner()).take();
    let Some(Omitted { passed, steps }) = omitted else {
        return;
    };
    if flags().json {
        object(json!({ "kind": "omitted", "passed": passed, "steps": steps }));
        return;
    }
    let counts: Vec<String> = passed
        .iter()
        .map(|(what, n)| format!("{what} {n}"))
        .collect();
    if !counts.is_empty() {
        println!("passed, not listed: {}", counts.join(", "));
    }
    if !steps.is_empty() {
        println!("left out by --brief: {}", steps.join(", "));
    }
}

/// Open points belong to the caller, outside any replayed report.
pub fn open(points: &[OpenPoint]) {
    if heard() {
        HEARD.with_borrow_mut(|out| out.get_or_insert_default().open.extend_from_slice(points));
    } else {
        OPEN.lock()
            .unwrap_or_else(|e| e.into_inner())
            .extend_from_slice(points);
    }
}

pub fn not_checked(what: String) {
    open(&[OpenPoint {
        kind: OpenKind::NotChecked,
        what,
        why: None,
    }]);
}

pub fn take_open() -> Vec<OpenPoint> {
    if heard() {
        return HEARD.with_borrow_mut(|out| std::mem::take(&mut out.get_or_insert_default().open));
    }
    std::mem::take(&mut *OPEN.lock().unwrap_or_else(|p| p.into_inner()))
}

/// The end of the command: what was left out, and with `--json` the exit code.
pub fn finish(code: ExitCode) -> ExitCode {
    omitted();
    let points = take_open();
    let mut tested = 0;
    let mut assumed = 0;
    let mut unchecked = 0;
    for p in points {
        match p.kind {
            OpenKind::Tested => tested += 1,
            OpenKind::Assumed => assumed += 1,
            OpenKind::NotChecked => unchecked += 1,
        }
        if flags().json {
            // A skipped check has a status. A deferred measurement carries its
            // reason as an open point, without issuing a verdict on it.
            let item = match (p.kind, &p.why) {
                (OpenKind::NotChecked, None) => {
                    json!({"kind":"check","basis":"not_checked","check":p.what,"status":"not_checked","text":p.line()})
                }
                _ => {
                    let basis = p.kind.tag().to_lowercase().replace(' ', "_");
                    json!({"kind":"open","basis":basis,"what":p.what,"why":p.why})
                }
            };
            object(item);
        } else {
            println!("{}", p.line());
        }
    }
    if flags().json {
        // `ExitCode` does not say its number.
        let exit = (0..=u8::MAX).find(|n| code == ExitCode::from(*n));
        object(
            json!({ "kind": "result", "exit": exit,"tested":tested,"assumed":assumed,"not_checked":unchecked }),
        );
    }
    code
}

#[cfg(test)]
mod tests {
    use super::*;

    fn style(terminal: bool, env: &[(&str, &str)]) -> Style {
        style_for(terminal, &Detector::from_env(env), |name| {
            let found = env.iter().find(|(k, _)| *k == name);
            found.map(|(_, v)| v.to_string())
        })
    }

    /// What a caller hears is what speaks against the design; the next one starts anew.
    #[test]
    fn a_listener_hears_what_did_not_pass() {
        let source = SourceMap::single("d.datum", "emit part;");
        let here = Span::new(5, 9);
        let (result, said) = hear(|| {
            line("a headline");
            note("a cache");
            check("pairs", Status::Pass, "CLEAR", "two parts");
            finding("motion", Status::Fail, "FAIL", "it collides");
            diagnostics(
                &[Diagnostic::note("fine", here).with_code("D0003")],
                &source,
            );
            diagnostics(
                &[Diagnostic::error("bad", here).with_code("D0001")],
                &source,
            );
            error("nothing was written");
            7
        });
        assert_eq!(result, 7);
        let (found, rest) = said.split_once('\n').unwrap();
        assert_eq!(found, "FAIL: it collides");
        assert!(
            rest.contains("[D0001] Error: bad") && rest.contains("d.datum:1:6"),
            "{rest}"
        );
        assert!(rest.ends_with("error: nothing was written\n"), "{rest}");
        assert!(!rest.contains("D0003"), "{rest}");

        let broken = std::panic::catch_unwind(|| hear(|| panic!("a broken check")));
        assert!(broken.is_err() && !heard());
        assert_eq!(hear(|| ()).1, "");
    }

    #[test]
    fn a_code_in_front_of_a_message_is_told_apart() {
        assert_eq!(coded("[E0477] no pin"), (Some("E0477"), "no pin"));
        assert_eq!(coded("[E0508] Error: a file"), (Some("E0508"), "a file"));
        assert_eq!(coded("[1, 2] is a list"), (None, "[1, 2] is a list"));
        assert_eq!(
            coded("no code [E0477] here"),
            (None, "no code [E0477] here")
        );
    }

    #[test]
    fn a_person_at_a_terminal_gets_the_drawing() {
        let xterm = ("TERM", "xterm-256color");
        assert_eq!(style(true, &[xterm]), Style::Colour);
        assert_eq!(style(true, &[xterm, ("NO_COLOR", "1")]), Style::Drawn);
        // https://no-color.org: only when it is not empty.
        assert_eq!(style(true, &[xterm, ("NO_COLOR", "")]), Style::Colour);
        // A person in the terminal of an editor with an agent in it.
        assert_eq!(
            style(true, &[xterm, ("CURSOR_TRACE_ID", "a")]),
            Style::Colour
        );
    }

    #[test]
    fn nobody_else_does() {
        assert_eq!(style(false, &[("TERM", "xterm-256color")]), Style::Plain);
        assert_eq!(style(true, &[("TERM", "dumb")]), Style::Plain);
        // Agents that run their commands in a pseudo-terminal.
        for agent in [
            ("CLAUDECODE", "1"),
            ("AI_AGENT", "claude-code"),
            ("CODEX_CI", "1"),
            ("CODEX_THREAD_ID", "0198"),
            ("GEMINI_CLI", "1"),
            ("CURSOR_AGENT", "1"),
        ] {
            let env = [("TERM", "xterm-256color"), agent];
            assert_eq!(style(true, &env), Style::Plain, "{agent:?}");
        }
    }
}
