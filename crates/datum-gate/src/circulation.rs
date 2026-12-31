//! Whether the links of a ride go round. A ride that is threaded in needs it before a file is written.

use std::process::ExitCode;

use datum_core::diag::SourceMap;

use crate::{gate_cache, motion, report, Undecided, EXIT_INDETERMINATE};

/// A circulation proof scoped to a deliverable. Only threaded rides use its margin.
pub struct Circulation {
    pub outcome: motion::MotionOutcome,
    /// The key of the cached verdict it is.
    pub reused: Option<String>,
    thread_span: Option<datum_core::Span>,
}

pub fn circulations(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    threaded_only: bool,
    reuse: bool,
) -> Vec<Circulation> {
    if design.rides.is_empty() {
        return Vec::new();
    }
    let mut seen = std::collections::BTreeSet::new();
    roots
        .iter()
        .copied()
        .filter(|root| seen.insert(*root))
        .filter_map(|root| {
            let scoped = design.scoped_to(root);
            let graph = datum_core::assembly::build_graph(&scoped);
            circulation(&scoped, &graph, threaded_only, reuse)
        })
        .collect()
}

pub fn circulation(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    threaded_only: bool,
    reuse: bool,
) -> Option<Circulation> {
    use datum_core::ir::RideAssembly;
    let ride = datum_core::ride::ride_in_graph(design, graph)?;
    let thread_span = match ride.assembly {
        RideAssembly::Thread { span, .. } => Some(span),
        _ => None,
    };
    if threaded_only && thread_span.is_none() {
        return None;
    }

    #[cfg(feature = "occt")]
    let kernel = format!("occt {}", datum_occt::occt_version());
    #[cfg(not(feature = "occt"))]
    let kernel = "stub";
    let cache = gate_cache::GateCache::from_env();
    let roots: Vec<_> = design.scope_root.into_iter().collect();
    let key = cache
        .as_ref()
        .map(|_| gate_cache::motion_key(design, &roots, &kernel));
    if let Some((cache, key)) = cache.as_ref().zip(key.as_ref()) {
        if let Some(v) = reuse.then(|| cache.load_motion(key)).flatten() {
            report::note(format_args!(
                "motion verdict reused from cache (key {})",
                key.hex
            ));
            return Some(Circulation {
                outcome: motion::MotionOutcome {
                    status: v.status,
                    shared_margin: v.shared_margin,
                    report: v.report,
                    diagnostics: v.diagnostics,
                    timings: Vec::new(),
                },
                reused: Some(key.hex.clone()),
                thread_span,
            });
        }
    }
    #[cfg(feature = "occt")]
    let mut backend = datum_occt::OcctBackend::new();
    #[cfg(not(feature = "occt"))]
    let mut backend = datum_core::geom::StubBackend::new();
    let outcome = motion::motion_outcome(design, graph, &mut backend);
    if let Some((cache, key)) = cache.as_ref().zip(key.as_ref()) {
        let verdict = gate_cache::MotionVerdict {
            status: outcome.status,
            shared_margin: outcome.shared_margin,
            report: outcome.report.clone(),
            diagnostics: outcome.diagnostics.clone(),
        };
        if let Err(e) = cache.store_motion(key, &verdict) {
            report::note(format_args!("the motion verdict could not be cached: {e}"));
        }
    }
    Some(Circulation {
        outcome,
        reused: None,
        thread_span,
    })
}

fn threading_circulation_status(
    status: datum_core::discharge::Status,
    margin: f64,
) -> datum_core::discharge::Status {
    use datum_core::discharge::Status;
    use datum_core::ride_motion::SHARED_CLEARANCE_MARGIN;
    if status == Status::Pass && (margin.is_nan() || margin < SHARED_CLEARANCE_MARGIN) {
        Status::Indeterminate
    } else {
        status
    }
}

pub fn report_threading_circulation(
    report: &Circulation,
    source: &SourceMap,
    full_report: bool,
) -> datum_core::discharge::Status {
    use datum_core::discharge::Status;
    let Some(span) = report.thread_span else {
        return Status::Pass;
    };
    let motion = &report.outcome;
    let status = threading_circulation_status(motion.status, motion.shared_margin);
    report::finding(
        "circulation",
        status,
        status.tag(),
        "threading circulation proof",
    );
    if !full_report && !motion.diagnostics.is_empty() {
        report::diagnostics(&motion.diagnostics, source);
    }
    if status != motion.status {
        let margin = if motion.shared_margin.is_nan() {
            "unmeasured".to_string()
        } else {
            format!("{} mm", motion.shared_margin)
        };
        let d = datum_core::Diagnostic::warning(
            format!(
                "the threading circulation clearance is {margin}; at least {} mm is required",
                datum_core::ride_motion::SHARED_CLEARANCE_MARGIN,
            ),
            span,
        )
        .with_code("W0750");
        report::diagnostics(&[d], source);
    }
    status
}

pub fn circulation_gate(
    reports: &[Circulation],
    source: &SourceMap,
    full_report: bool,
    undecided: &Undecided,
) -> Result<(), ExitCode> {
    let status = reports
        .iter()
        .fold(datum_core::discharge::Status::Pass, |status, report| {
            datum_core::joint::worst(
                status,
                report_threading_circulation(report, source, full_report),
            )
        });
    require_threading_circulation(status, undecided)
}

pub fn require_threading_circulation(
    status: datum_core::discharge::Status,
    undecided: &Undecided,
) -> Result<(), ExitCode> {
    use datum_core::discharge::Status;
    match status {
        Status::Pass => Ok(()),
        Status::Fail => {
            report::error("the threading circulation proof failed — nothing was written");
            Err(ExitCode::FAILURE)
        }
        Status::Indeterminate if undecided.lets_circulation() => {
            report::warning("the threading circulation proof is INDETERMINATE; writing anyway (--allow-indeterminate)");
            Ok(())
        }
        Status::Indeterminate => {
            report::error("the threading circulation proof is INDETERMINATE — nothing was written (pass --allow-indeterminate to write anyway)");
            Err(ExitCode::from(EXIT_INDETERMINATE))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::discharge::Status;
    use datum_core::ride_motion::SHARED_CLEARANCE_MARGIN;

    #[test]
    fn circulation_requires_a_measured_margin() {
        for margin in [f64::NAN, 0.0, SHARED_CLEARANCE_MARGIN * 0.5] {
            assert_eq!(
                threading_circulation_status(Status::Pass, margin),
                Status::Indeterminate
            );
        }
        for margin in [SHARED_CLEARANCE_MARGIN, f64::INFINITY] {
            assert_eq!(
                threading_circulation_status(Status::Pass, margin),
                Status::Pass
            );
            assert_eq!(
                threading_circulation_status(Status::Fail, margin),
                Status::Fail
            );
        }
    }
}
