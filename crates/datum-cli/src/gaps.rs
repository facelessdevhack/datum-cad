//! How near the parts of a moving machine come to each other: the lines under a sweep.

use crate::report;
use datum_core::discharge::Status;
use datum_core::ir::Design;
use datum_core::motion_check::{Nearest, Shown, Sweep, GAP_MM, NEAR_MM};

/// A bound this near (mm) to the measured gap is not worth a word.
const TELLING_MM: f64 = 0.01;

/// The most pairs without a measurement one line names.
const NAMED: usize = 4;

/// What a requirement names or what is nearer than [`NEAR_MM`] always; the rest is left out with
/// `--brief`, but not a pair that was not measured and may be that near. How small a gap may be elsewhere is told in
/// the full report, and with `--brief` for what a requirement names.
pub(crate) fn print(design: &Design, sweep: &Sweep, name: impl Fn(usize) -> String) {
    let shown = Shown::of(design, sweep.joint);
    let drive = format!(
        "{} #{}",
        design.mech_joints[sweep.joint].kind.form(),
        sweep.joint
    );
    let mut beyond = 0;
    let mut unmeasured: Vec<String> = Vec::new();
    for g in &sweep.gaps {
        let [a, b] = g.with;
        let pair = format!("`{}`{a} / `{}`{b}", name(g.a), name(g.b));
        let (near, text) = match g.nearest {
            Nearest::Seen { gap, at, least } => {
                // (`at` counts as the report does.)
                let at = shown.text(at - shown.value(0.0));
                // (With `--brief` only for what a requirement names: nearly every level stretch
                // of a machine has such a bound.)
                let bound = if gap - least > TELLING_MM && (g.asked || !report::brief()) {
                    format!("; elsewhere it may be down to {least:.3}mm")
                } else {
                    String::new()
                };
                (
                    gap < NEAR_MM,
                    format!("smallest gap seen {gap:.3}mm, with {drive} at {at}{bound}"),
                )
            }
            Nearest::Beyond if !g.asked => {
                beyond += 1;
                continue;
            }
            Nearest::Beyond => (false, format!("at no sample nearer than {GAP_MM:.0}mm")),
            Nearest::Unmeasured { least } if !g.asked && least < NEAR_MM => {
                unmeasured.push(pair);
                continue;
            }
            Nearest::Unmeasured { least } if least > TELLING_MM => (
                false,
                format!("gap not measured, but not smaller than {least:.3}mm"),
            ),
            Nearest::Unmeasured { .. } => (true, "gap not measured".into()),
        };
        let text = format!("{pair} — {text}");
        if g.asked || near {
            report::line(format_args!("  gap: {text}"));
        } else {
            report::check("gap", Status::Pass, "  gap", text);
        }
    }
    // (Never left out: any of them may be near.)
    if !unmeasured.is_empty() {
        let more = unmeasured.len().saturating_sub(NAMED);
        unmeasured.truncate(NAMED);
        let more = if more > 0 {
            format!(", {more} more pair(s)")
        } else {
            String::new()
        };
        let named = unmeasured.join(", ");
        report::line(format_args!("  gap: {named}{more} — gap not measured"));
    }
    if beyond > 0 {
        report::check(
            "gap",
            Status::Pass,
            "  gap",
            format_args!("{beyond} other moving pair(s) at no sample nearer than {GAP_MM:.0}mm"),
        );
    }
}
