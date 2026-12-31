//! The gate that a design passes before a file of it is written.

use std::process::ExitCode;

use datum_core::diag::SourceMap;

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

    let holds =
        crate::evidence::assess(design, roots, source, crate::evidence::Stage::Write, checks);
    if holds != ExitCode::SUCCESS {
        return Err(holds);
    }
    let (report, orders) = gate_verdict(design, roots);
    let joints = joint_gate(&report, &orders, source, false, undecided);
    if joints == Err(ExitCode::FAILURE) && motion_report.is_none() {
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
    if checks.obligations {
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
