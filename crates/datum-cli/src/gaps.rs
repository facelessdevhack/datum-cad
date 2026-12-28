//! How near the parts of a moving machine come to each other: the lines under a sweep.

use crate::report;
use datum_core::discharge::Status;
use datum_core::ir::Design;
use datum_core::motion_check::{Nearest, Shown, Sweep, GAP_MM, NEAR_MM};

/// A bound this near (mm) to the measured gap is not worth a word.
const TELLING_MM: f64 = 0.01;

/// What a requirement names or what is nearer than [`NEAR_MM`] always; the rest is left out with
/// `--brief`.
pub(crate) fn print(design: &Design, sweep: &Sweep, name: impl Fn(usize) -> String) {
    let shown = Shown::of(design, sweep.joint);
    let drive = format!(
        "{} #{}",
        design.mech_joints[sweep.joint].kind.form(),
        sweep.joint
    );
    let mut beyond = 0;
    for g in &sweep.gaps {
        let (near, text) = match g.nearest {
            Nearest::Seen { gap, at, least } => {
                // (`at` counts as the report does.)
                let at = shown.text(at - shown.value(0.0));
                let bound = if gap - least > TELLING_MM {
                    format!(", at no sample less than {least:.3}mm")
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
            Nearest::Beyond => (false, format!("nowhere seen nearer than {GAP_MM:.0}mm")),
            Nearest::Unmeasured => (false, "gap not measured".into()),
        };
        let text = format!("`{}` / `{}` — {text}", name(g.a), name(g.b));
        if g.asked || near {
            report::line(format_args!("  gap: {text}"));
        } else {
            report::check("gap", Status::Pass, "  gap", text);
        }
    }
    if beyond > 0 {
        report::check(
            "gap",
            Status::Pass,
            "  gap",
            format_args!("{beyond} other moving pair(s) nowhere seen nearer than {GAP_MM:.0}mm"),
        );
    }
}
