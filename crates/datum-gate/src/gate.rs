//! The gate that a design passes before a file of it is written.

use std::process::ExitCode;

use datum_core::diag::SourceMap;
use datum_core::{fem_run::FemRunOptions, geom::FEM_ELEMENTS_ENV};

use crate::circulation::{circulation_gate, circulations, Circulation};
use crate::joints::{gate_verdict, joint_gate};
use crate::requirements::{print_obligation_results, Within};
use crate::{combine_exit, gaps, report, spring_report, Undecided};

/// The NAMES GATE of every command that writes geometry (`build -o`, `export`, `export
/// --target`, `assembly -o`; LANGUAGE.md §7.5): a part name the project's registry does not
/// hold yet (`W0200`) reaches no file — each is `E0209` here and the command exits `1`
/// before anything is written.
pub fn names_gate(
    diagnostics: &[datum_core::Diagnostic],
    source: &SourceMap,
) -> Result<(), ExitCode> {
    let refusals = datum_core::naming::unregistered_refusals(diagnostics);
    if refusals.is_empty() {
        return Ok(());
    }
    report::diagnostics(&refusals, source);
    report::error(format_args!(
        "{} part name{} not in the registry — nothing written (`datum names \
         register <path>` records {})",
        refusals.len(),
        if refusals.len() == 1 { " is" } else { "s are" },
        if refusals.len() == 1 { "it" } else { "them" }
    ));
    Err(ExitCode::FAILURE)
}

/// The requirements about the place of a part: they need nothing built.
pub fn placed(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
) -> datum_core::discharge::DischargeReport {
    datum_core::discharge::DischargeReport {
        results: datum_core::position::judge(design, roots)
            .into_values()
            .collect(),
        ..Default::default()
    }
}

/// Why nothing is written of a design with a part in the wrong place.
pub const MISPLACED: &str = "a part is not where it is required to be — nothing was written";

/// Says which requirements about the place of a part are broken: that is known before anything is
/// built, so nothing is written then.
pub fn misplaced(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    source: &SourceMap,
) -> ExitCode {
    let mut placed = placed(design, roots);
    placed.results.retain(|r| r.status.is_hard_fail());
    if placed.results.is_empty() {
        return ExitCode::SUCCESS;
    }
    print_obligation_results(design, &placed, source, Within::Export, &[]);
    report::error(MISPLACED);
    ExitCode::FAILURE
}

/// Which of the design's own requirements a file has to meet.
#[derive(Clone, Copy, Debug)]
pub struct Checks {
    pub proven: bool,
    pub obligations: bool,
    /// Solve what needs FEM; else it is indeterminate.
    pub fem: bool,
}

/// THE SINGLE PRE-WRITE HOOK (D13 / record R11). Every command that writes a geometry
/// artifact calls this after the design compiled and BEFORE its first byte reaches the
/// disk: `build -o`, `assembly -o` and, through [`crate::export::admit`], `export -o` and Python
/// `export_parts` (before the output directory is even created). `Err(code)` refuses the write:
/// the command exits with `code` and NOTHING is written.
///
/// Retained joints and springs are proven in their own emitted roots. The optional
/// force obligations also run here so a failed load requirement cannot ship a file, and so do the
/// requirements about the place of a part.
/// Threaded rides also need a passing circulation before any export.
pub fn pre_write_gate(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    source: &SourceMap,
    checks: Checks,
    undecided: &Undecided,
    motion_report: Option<&mut Vec<Circulation>>,
) -> Result<Vec<gaps::Way>, ExitCode> {
    use datum_core::discharge::Status;

    let stage = if checks.proven {
        crate::evidence::Stage::Proof
    } else {
        crate::evidence::Stage::Write
    };
    let holds = crate::evidence::assess(design, roots, source, stage, checks);
    if !checks.proven && holds != ExitCode::SUCCESS {
        return Err(holds);
    }
    let strict = Undecided::default();
    let undecided = if checks.proven { &strict } else { undecided };
    let (report, orders) = gate_verdict(design, roots);
    let initial = if checks.proven {
        let mounting = crate::mounting_pose::Orders::new(design, roots, &report, &orders);
        combine_exit(
            holds,
            crate::proven::check(design, roots, source, checks.fem, &mounting),
        )
    } else {
        holds
    };
    let joints = joint_gate(&report, &orders, source, false, undecided);
    if !checks.proven && joints == Err(ExitCode::FAILURE) && motion_report.is_none() {
        return Err(ExitCode::FAILURE);
    }
    let reports = circulations(design, roots, true, true);
    let motion = circulation_gate(&reports, source, motion_report.is_some(), undecided);
    if let Some(output) = motion_report {
        *output = reports;
    }
    let mut code = combine_exit(
        joints.err().unwrap_or(ExitCode::SUCCESS),
        motion.err().unwrap_or(ExitCode::SUCCESS),
    );
    code = combine_exit(initial, code);
    if checks.obligations && !checks.proven {
        code = combine_exit(code, misplaced(design, roots, source));
    }
    let mut ways = Vec::new();
    if !design.spring_sites.is_empty() || datum_core::spring_statics::requested(design) {
        let mounting = Some((&report, &orders[..]));
        let physics;
        (physics, ways) = spring_report::check_roots(design, roots, source, mounting);
        let force = if checks.obligations {
            spring_report::force_obligations(design, roots, source, Within::Export)
        } else {
            Status::Pass
        };
        let fem = spring_report::fem_status(design, roots, source, checks.fem, None, true);
        let status = datum_core::joint::worst(datum_core::joint::worst(physics, force), fem);
        let springs = spring_report::allow_write(status, undecided);
        code = combine_exit(code, springs.err().unwrap_or(ExitCode::SUCCESS));
    }
    if code != ExitCode::SUCCESS || !checks.obligations {
        gaps::not_judged(design, &ways);
        ways.clear();
    }
    match code {
        ExitCode::SUCCESS => Ok(ways),
        code => Err(code),
    }
}

/// The FEM run options from the environment: `DATUM_FEM_TIMEOUT` (seconds, > 0) raises or
/// lowers the wall-clock limit of each mesh or solve (default 600 s) — an assembly's
/// contact solve on a big part can need more. [`FEM_ELEMENTS_ENV`] (> 0) is the most tetrahedra of
/// a mesh, also of one that datum makes finer by itself. An unparsable value keeps the default.
pub fn fem_run_options() -> FemRunOptions {
    let mut opts = FemRunOptions::default();
    if let Some(t) = fem_timeout(std::env::var("DATUM_FEM_TIMEOUT").ok().as_deref()) {
        opts.limits.timeout = t;
    }
    if let Some(n) = fem_elements(std::env::var(FEM_ELEMENTS_ENV).ok().as_deref()) {
        opts.limits.element_cap = n;
        opts.limits.spend_cap = true;
    }
    opts
}

fn fem_elements(v: Option<&str>) -> Option<u64> {
    v?.trim().parse().ok().filter(|&n| n > 0)
}

/// A `DATUM_FEM_TIMEOUT` value as a duration: `None` (the default stays) for no value, one that
/// is no number, not finite or not positive — and one no `Duration` holds (`1e20` s would panic
/// `Duration::from_secs_f64`).
fn fem_timeout(v: Option<&str>) -> Option<std::time::Duration> {
    v.and_then(|v| v.trim().parse::<f64>().ok())
        .filter(|s| s.is_finite() && *s > 0.0)
        .and_then(|s| std::time::Duration::try_from_secs_f64(s).ok())
}

#[cfg(test)]
mod tests {
    use super::{fem_elements, fem_timeout};
    use std::time::Duration;

    #[test]
    fn a_number_of_elements_that_is_none_keeps_the_default() {
        assert_eq!(fem_elements(Some(" 2000000 ")), Some(2_000_000));
        for v in ["", "0", "-1", "1e6", "many"] {
            assert_eq!(fem_elements(Some(v)), None, "{v}");
        }
        assert_eq!(fem_elements(None), None);
    }

    #[test]
    fn a_fem_timeout_no_duration_holds_keeps_the_default() {
        assert_eq!(fem_timeout(Some(" 900 ")), Some(Duration::from_secs(900)));
        assert_eq!(fem_timeout(Some("0.5")), Some(Duration::from_millis(500)));
        // `Duration::from_secs_f64(1e20)` panics: the default stays instead.
        assert_eq!(fem_timeout(Some("1e20")), None);
        for v in ["0", "-5", "inf", "NaN", "zehn", ""] {
            assert_eq!(fem_timeout(Some(v)), None, "{v}");
        }
        assert_eq!(fem_timeout(None), None);
    }
}
