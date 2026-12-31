//! Measurements required before a strict write, including assemblies without snap joints.

use crate::{combine_exit, kernel, mounting_pose::Orders, report, status_exit};
use datum_core::assembly;
use datum_core::diag::SourceMap;
use datum_core::discharge::{self, Status};
use datum_core::geom::GeometryBackend;
use datum_core::ir::{Design, ShapeId};
use std::process::ExitCode;

pub(crate) fn check(
    design: &Design,
    roots: &[ShapeId],
    source: &SourceMap,
    fem: bool,
    orders: &Orders<'_>,
) -> ExitCode {
    #[cfg(feature = "occt")]
    let mut backend = datum_occt::OcctBackend::new();
    #[cfg(not(feature = "occt"))]
    let mut backend = datum_core::geom::StubBackend::new();

    let mut code = crate::laser::verify(design, roots, source)
        .err()
        .unwrap_or(ExitCode::SUCCESS);
    if !design.obligations.is_empty() {
        let options = discharge::DischargeOptions {
            fem: fem.then(crate::gate::fem_run_options),
            ..discharge::DischargeOptions::on_emitted(roots.to_vec())
        };
        let measured = discharge::discharge_with_check_view(design, &mut backend, &options);
        if measured.status() != Status::Pass {
            crate::requirements::print_obligation_results(
                design,
                &measured,
                source,
                crate::requirements::Within::Export,
                &[],
            );
        } else {
            code =
                crate::evidence::conclude(code, true, &crate::requirements::open_points(&measured));
        }
        code = combine_exit(code, status_exit(measured.status()));
    }
    let channels = datum_core::channel::check_channels(design, &mut backend);
    for c in channels
        .channels
        .iter()
        .filter(|c| c.status != Status::Pass)
    {
        report::finding("insertion channel", c.status, c.status.tag(), &c.detail);
        code = combine_exit(code, status_exit(c.status));
    }
    let mut seen = std::collections::BTreeSet::new();
    for i in 0..roots.len().max(1) {
        let root = roots.get(i).copied();
        if !seen.insert(root) {
            continue;
        }
        let scoped = datum_core::joint::scoped_design(design, root);
        code = combine_exit(
            code,
            assembly_check(&scoped, i, source, orders, &mut backend),
        );
    }
    code
}

fn assembly_check(
    design: &Design,
    index: usize,
    source: &SourceMap,
    orders: &Orders<'_>,
    backend: &mut impl GeometryBackend,
) -> ExitCode {
    let graph = assembly::build_graph(design);
    let mut code = ExitCode::SUCCESS;
    let places = datum_core::stack_height::diagnostics(design, &graph);
    if !places.is_empty() {
        report::diagnostics(&places, source);
        code = status_exit(Status::Indeterminate);
    }
    let skipped = crate::evidence::mounting_open(design, &graph);
    if skipped {
        code = combine_exit(code, status_exit(Status::Indeterminate));
    }
    if graph.parts.len() < 2 {
        return code;
    }
    let solved = assembly::solve(design, &graph);
    let view = datum_core::mechanism::check_view(design);
    let motion = kernel::motion_report(&view, design, &graph, false, 0);
    let (loose, held) = kernel::loose_report(design, &graph, &solved, &motion.statics.stops);
    let support = held.support(design, &graph);
    let mut diagnostics = datum_core::retention::retention_diagnostics(design, &held);
    diagnostics.extend(datum_core::retention::preload_diagnostics(
        design,
        &graph,
        &loose,
        &held,
        &motion.statics,
    ));
    report::diagnostics(&diagnostics, source);
    for part in &loose.loose {
        let status = part.reason.status();
        report::loose(
            status,
            format!(
                "part #{}: {}",
                part.member,
                part.detail.as_deref().unwrap_or(part.reason.label())
            ),
        );
        code = combine_exit(code, status_exit(status));
    }
    let pairs = datum_core::assembly_collision::check_collisions_in_view(
        &view,
        design,
        &graph,
        backend,
        datum_core::assembly_collision::PairFilter::BoundingBox,
    );
    if pairs.has_collision() || pairs.indeterminate() > 0 {
        for p in pairs.pairs.iter().filter(|p| p.status != Status::Pass) {
            report::finding(
                "part pairs",
                p.status,
                p.status.tag(),
                format!("parts #{} / #{} — {}", p.a, p.b, p.detail),
            );
        }
        if pairs.has_collision() {
            report::error("the assembly has colliding parts");
            code = ExitCode::FAILURE;
        } else {
            report::warning("could not measure every part pair");
            code = combine_exit(code, status_exit(Status::Indeterminate));
        }
    }
    if motion.status() != Status::Pass {
        crate::sweeps::print_motion_on(design, &graph, &motion, index + 1, &support);
        crate::sweeps::print_teeth(design, &graph, &motion, source);
        report::diagnostics(&motion.spring_diagnostics, source);
        report::error("the motion check did not pass");
        code = combine_exit(code, status_exit(motion.status()));
    }
    for j in &motion.unswept_free {
        report::open(&[datum_core::basis::OpenPoint {
            kind: datum_core::basis::OpenKind::NotChecked,
            what: format!("free turn of pivot #{j}"),
            why: Some("give the pivot a range".into()),
        }]);
        code = combine_exit(code, status_exit(Status::Indeterminate));
    }
    let dovetails = datum_core::dovetail::report(design, &graph, &solved, backend);
    report::diagnostics(&dovetails.kernel_diagnostics(design), source);
    code = combine_exit(code, status_exit(dovetails.status()));
    if let Some(order) = orders.settled(index) {
        let mut access =
            datum_core::accessibility::check_accessibility(&view, &graph, &solved, backend);
        if skipped {
            for what in access.unchecked_tools(&order) {
                report::not_checked(what);
            }
        }
        let covered = access.judge_in_order(design, &graph, &order);
        report::diagnostics(&covered, source);
        for f in access.fasteners.iter().filter(|f| f.status != Status::Pass) {
            report::finding("screw access", f.status, f.tag(), &f.detail);
            code = combine_exit(code, status_exit(f.status));
        }
        if !order.is_ordered() && order.outcome != datum_core::insertion::OrderOutcome::NotChecked {
            report::order_on("insertion order", &order, support.overall());
        }
        code = combine_exit(code, status_exit(order.status()));
    } else {
        report::warning("the mounting order could not be measured");
        code = combine_exit(code, status_exit(Status::Indeterminate));
    }
    code
}
