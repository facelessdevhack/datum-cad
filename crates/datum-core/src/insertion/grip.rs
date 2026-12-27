//! How a bolt is held in the part it is screwed into, and the warning when that is little: less of it in
//! its thread than it is wide (`W0560`). One that is in it by less than one turn is no order at all
//! ([`super::reach`]).

use super::{HardwareKind, HardwareStep, InsertionOrder};
use crate::assembly::{member_display_names, member_in_words, AssemblyGraph};
use crate::diag::Diagnostic;
use crate::ir::{Connector, Design, StandardPartKind};
use crate::mounting::fmt;

/// Less than this (mm) short of what a bolt should have is nothing to tell.
const LEAST_MM: f64 = 1e-3;

/// What holds a bolt.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HoldBy {
    /// The thread of the part it is screwed into, or what it cuts one into.
    Thread,
    /// Nothing that is modelled: its hole is wider than its thread there.
    Nothing,
    /// The nut under that part, or the insert in its hole ([`crate::ir::Connector::nut`]).
    Nut,
    Insert,
}

impl HoldBy {
    /// The one with this number (`as u8`).
    pub fn of(number: u8) -> Option<HoldBy> {
        let all = [HoldBy::Thread, HoldBy::Nothing, HoldBy::Nut, HoldBy::Insert];
        all.into_iter().find(|by| *by as u8 == number)
    }
}

/// What holds a bolt, and how much of that (mm) there is along its line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hold {
    pub by: HoldBy,
    pub all: f64,
}

/// Equal bolts of one pair of parts: the first of them, its number of the screw, and how many they are.
type Equal<'a> = (&'a HardwareStep, usize, usize);

impl InsertionOrder {
    /// The warnings for its bolts that hold little, equal ones of one pair of parts in one.
    pub fn grip_warnings(&self, design: &Design, graph: &AssemblyGraph) -> Vec<Diagnostic> {
        let mut found: Vec<Equal> = Vec::new();
        for step in &self.hardware {
            let (HardwareKind::Bolt { screw, .. }, Some(_)) = (step.kind, step.hold) else {
                continue;
            };
            let name = |i: usize| design.standard_parts.get(i).map(|p| &p.designation);
            let alike = |(first, its, _): &&mut Equal| {
                first.members == step.members
                    && name(*its) == name(screw)
                    && first.hold.map(|h| h.by) == step.hold.map(|h| h.by)
                    && (first.engaged - step.engaged).abs() < LEAST_MM
            };
            match found.iter_mut().find(alike) {
                Some((.., n)) => *n += 1,
                None => found.push((step, screw, 1)),
            }
        }
        let names = member_display_names(design, graph);
        let told = found.into_iter();
        told.filter_map(|equal| of_equal_bolts(design, equal, &names))
            .collect()
    }
}

fn of_equal_bolts(
    design: &Design,
    (step, screw, n): Equal,
    names: &[String],
) -> Option<Diagnostic> {
    let screw = design.standard_parts.get(screw)?;
    let hold = step.hold?;
    let [into, clamped] = step.members.map(|m| member_in_words(names, m));
    let name = &screw.designation;
    let (bolts, are) = match n {
        1 => (format!("the bolt `{name}`"), "is"),
        n => (format!("the {n} bolts `{name}`"), "are"),
    };
    let wants = screw.dimensions.get("nominal")?.value;
    let deep = step.engaged;
    let more = hold.all.min(wants) - deep;
    let length = screw.dimensions.get("length")?.value;
    let longer = || {
        let longer = more > LEAST_MM;
        longer.then(|| format!("it has to be {} mm long at least", fmt(length + more)))
    };
    let why = match hold.by {
        HoldBy::Nothing => {
            let size = crate::ir::format_value(wants).replace('.', "_");
            format!(
                "nothing that is modelled holds {bolts} through {clamped} in {into}: the hole there is \
                 wider than the thread. Say what does, `bolt(…, hex_nut(M{size}))` or `bolt(…, \
                 thread_insert(M{size}, <length>))`, or make the hole narrower"
            )
        }
        HoldBy::Nut if more > LEAST_MM => format!(
            "{bolts} through {clamped} {are} only {} mm in the nut under {into}, which is {} mm high: {}",
            fmt(deep),
            fmt(hold.all),
            longer()?
        ),
        HoldBy::Thread | HoldBy::Insert if wants - deep > LEAST_MM => {
            let (thread, there) = match hold.by {
                HoldBy::Insert => ("insert", "insert"),
                _ => ("thread", "thread there"),
            };
            let shorter = (wants - hold.all > LEAST_MM)
                .then(|| format!("the {there} is only {} mm long", fmt(hold.all)));
            let what: Vec<String> = shorter.into_iter().chain(longer()).collect();
            // (Of an insert that is too short on its own [`short_insert`] tells.)
            if hold.by == HoldBy::Insert && more <= LEAST_MM {
                return None;
            }
            format!(
                "{bolts} through {clamped} {are} only {} mm in the {thread} in {into}, less than the \
                 diameter ({} mm), and may tear out: {}",
                fmt(deep),
                fmt(wants),
                what.join("; ")
            )
        }
        _ => return None,
    };
    let span = design.connectors.get(step.connector)?.span;
    Some(Diagnostic::warning(why, span).with_code("W0560"))
}

/// The warning for a bolt whose insert is shorter than its diameter: however long the bolt is, no more of it is held.
pub(crate) fn short_insert(design: &Design, connector: &Connector) -> Option<Diagnostic> {
    let insert = design.standard_parts.get(connector.nut?)?;
    let [length, wide] = ["length", "nominal"].map(|k| insert.dimensions.get(k).map(|q| q.value));
    let (length, wide) = (length?, wide?);
    let short = insert.kind == StandardPartKind::ThreadInsert && wide - length > LEAST_MM;
    let why = || {
        format!(
            "the thread insert `{}` is only {} mm long: less of its bolt is in it than the diameter ({} \
             mm), and it may tear out. Take a longer insert",
            insert.designation,
            fmt(length),
            fmt(wide)
        )
    };
    short.then(|| Diagnostic::warning(why(), connector.span).with_code("W0560"))
}
