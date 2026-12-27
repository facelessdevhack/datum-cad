//! How a bolt is held in the part it is screwed into, and the warning when that is little: less of it in
//! its thread than it is wide (`W0560`). One that is in it by less than one turn is no order at all
//! ([`super::reach`]).

use super::{HardwareKind, HardwareStep, InsertionOrder};
use crate::assembly::{member_display_names, member_in_words, AssemblyGraph};
use crate::diag::Diagnostic;
use crate::ir::Design;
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
}

impl HoldBy {
    /// The one with this number (`as u8`).
    pub fn of(number: u8) -> Option<HoldBy> {
        [HoldBy::Thread, HoldBy::Nothing]
            .into_iter()
            .find(|by| *by as u8 == number)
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
    let why = match hold.by {
        HoldBy::Thread if wants - deep > LEAST_MM => {
            let more = hold.all.min(wants) - deep;
            let longer = (more > LEAST_MM).then(|| format!("take one {} mm longer", fmt(more)));
            let thicker = (wants - hold.all > LEAST_MM)
                .then(|| format!("the thread there is only {} mm long", fmt(hold.all)));
            let what: Vec<String> = thicker.into_iter().chain(longer).collect();
            format!(
                "{bolts} through {clamped} {are} only {} mm in the thread in {into}, less than the \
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
