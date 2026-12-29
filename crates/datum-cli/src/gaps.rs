//! How near the parts of a moving machine come to each other: the `gap:` lines. The pairs that a
//! `clearance` requirement names are told with the requirement ([`Way`]), the others under their
//! sweep ([`Others`]).

use std::collections::BTreeSet;

use crate::report;
use datum_core::discharge::Status;
use datum_core::ir::Design;
use datum_core::motion_check::{Nearest, PairGap, Shown, Sweep, GAP_MM, NEAR_MM, SAME_MM};

mod way;

pub(crate) use way::{not_judged, told, ways, Required, Way};

/// A bound this near (mm) to the measured gap is not worth a word.
const TELLING_MM: f64 = 0.01;

/// The most pairs without a measurement one line names.
const NAMED: usize = 4;

/// The most pairs nearer than [`NEAR_MM`] that `--brief` lists.
const NEAREST: usize = 10;

fn members(g: &PairGap) -> (usize, usize) {
    (g.a.min(g.b), g.a.max(g.b))
}

/// Where a pair with this gap (mm) stands in a list with the nearest first: of the same gap the
/// first two parts.
fn nearness(gap: f64, g: &PairGap) -> (i64, (usize, usize)) {
    ((gap / SAME_MM).round() as i64, members(g))
}

/// The two parts of a pair, and what was measured of them beside the parts as drawn.
fn names(g: &PairGap, name: &impl Fn(usize) -> String) -> String {
    let [a, b] = g.with;
    format!("`{}`{a} / `{}`{b}", name(g.a), name(g.b))
}

/// What was measured of the two parts beside the parts as drawn, for a program.
pub(crate) fn measured_as(g: &PairGap, name: &impl Fn(usize) -> String) -> Vec<String> {
    let both = [(g.a, g.with[0]), (g.b, g.with[1])];
    // (What is said after the name of a part begins with a space.)
    let said = |(m, with): (usize, &str)| format!("`{}`{with}", name(m));
    let beside = both.into_iter().filter(|(_, with)| !with.is_empty());
    beside.map(said).collect()
}

/// A driver value as the sweep keeps it with a gap.
fn at(shown: Shown, at: f64) -> String {
    shown.text(at - shown.value(0.0))
}

/// `; elsewhere it may be down to 0.183mm`, where that says more than the gap.
fn elsewhere(gap: f64, least: f64) -> String {
    if gap - least > TELLING_MM {
        format!("; elsewhere it may be down to {least:.3}mm")
    } else {
        String::new()
    }
}

/// `, but not smaller than 1.200mm`, where that is known of what was not measured.
fn at_least(least: f64) -> String {
    if least > TELLING_MM {
        format!(", but not smaller than {least:.3}mm")
    } else {
        String::new()
    }
}

/// The pairs of a sweep that no requirement names, as the report lists them.
pub(crate) struct Others<'s> {
    /// Nearer than [`NEAR_MM`], the nearest first; with `--brief` the first [`NEAREST`].
    near: Vec<&'s PairGap>,
    /// How many more of them there are.
    more: usize,
    /// Known to stay [`NEAR_MM`] apart where they were measured, or altogether. (Not listed with
    /// `--brief`.)
    wide: Vec<&'s PairGap>,
    /// Not measured, and maybe nearer than that.
    unmeasured: Vec<&'s PairGap>,
    /// How many are at no sample nearer than [`GAP_MM`].
    beyond: usize,
}

impl<'s> Others<'s> {
    /// `named`: the pairs of the requirements, the smaller index first.
    pub(crate) fn of(sweep: &'s Sweep, named: &BTreeSet<(usize, usize)>) -> Others<'s> {
        let (mut near, mut wide, mut unmeasured, mut beyond) = (vec![], vec![], vec![], 0);
        for g in sweep.gaps.iter().filter(|g| !named.contains(&members(g))) {
            match g.nearest {
                Nearest::Beyond { .. } => beyond += 1,
                Nearest::Seen { gap, .. } if gap < NEAR_MM => near.push((nearness(gap, g), g)),
                Nearest::Unmeasured { least } if least < NEAR_MM => unmeasured.push(g),
                Nearest::Seen { gap: from, .. } | Nearest::Unmeasured { least: from } => {
                    wide.push((nearness(from, g), g));
                }
            }
        }
        let sorted = |mut list: Vec<(_, &'s PairGap)>| -> Vec<&'s PairGap> {
            list.sort_unstable_by_key(|(at, _)| *at);
            list.into_iter().map(|(_, g)| g).collect()
        };
        let mut near = sorted(near);
        let all = near.len();
        if report::brief() {
            near.truncate(NEAREST);
        }
        Others {
            more: all - near.len(),
            near,
            wide: sorted(wide),
            unmeasured,
            beyond,
        }
    }

    /// The pairs that `--brief` names, the smaller index first.
    pub(crate) fn in_short(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        let unmeasured = self.unmeasured.iter().take(NAMED);
        self.near.iter().chain(unmeasured).map(|g| members(g))
    }

    /// The lines under a sweep.
    pub(crate) fn print(&self, design: &Design, sweep: &Sweep, name: impl Fn(usize) -> String) {
        let shown = Shown::of(design, sweep.joint);
        let drive = crate::machine::joint_name(design, sweep.joint);
        let text = |g: &PairGap| {
            let said = match g.nearest {
                Nearest::Seen {
                    gap,
                    at: there,
                    least,
                } => {
                    let there = at(shown, there);
                    let bound = match report::brief() {
                        true => String::new(),
                        false => elsewhere(gap, least),
                    };
                    format!("smallest gap seen {gap:.3}mm, with {drive} at {there}{bound}")
                }
                Nearest::Beyond { .. } => format!("at no sample nearer than {GAP_MM:.0}mm"),
                Nearest::Unmeasured { least } => format!("gap not measured{}", at_least(least)),
            };
            format!("{} — {said}", names(g, &name))
        };
        for g in &self.near {
            report::line(format_args!("  gap: {}", text(g)));
        }
        if self.more > 0 {
            report::line(format_args!(
                "  gap: … and {} more below {NEAR_MM:.0}mm",
                self.more
            ));
        }
        let shown_of = match report::brief() {
            true => NEAREST,
            false => usize::MAX,
        };
        for g in sweep.fitted_gaps.iter().take(shown_of) {
            let ([a, b], there) = (&g.names, at(shown, g.at));
            report::line(format_args!(
                "  gap: {a} / {b} — smallest gap seen {:.3}mm, with {drive} at {there}",
                g.gap
            ));
        }
        for g in &self.wide {
            report::check("gap", Status::Pass, "  gap", text(g));
        }
        if !self.unmeasured.is_empty() {
            let all = self.unmeasured.iter();
            let named: Vec<String> = all.take(NAMED).map(|g| names(g, &name)).collect();
            let more = match self.unmeasured.len() - named.len() {
                0 => String::new(),
                more => format!(", {more} more pair(s)"),
            };
            let named = named.join(", ");
            report::line(format_args!("  gap: {named}{more} — gap not measured"));
        }
        if self.beyond > 0 {
            report::check(
                "gap",
                Status::Pass,
                "  gap",
                format_args!(
                    "{} other moving pair(s) at no sample nearer than {GAP_MM:.0}mm",
                    self.beyond
                ),
            );
        }
    }
}
