//! The proofs of the retained joints, and the order in which their parts go in.

use std::process::ExitCode;

use datum_core::diag::SourceMap;

use crate::kernel::{insertion_order_with, kernel_version};
use crate::{gate_cache, mounting_pose, report, Undecided, EXIT_INDETERMINATE};

/// THE GATE'S VERDICT over `design`'s deliverables `roots`: the joint report (every row's
/// insertion verdict folded in) and each jointed deliverable's insertion order. Reused
/// from the gate-verdict cache ([`gate_cache`], `DATUM_GATE_CACHE`) when an entry with an
/// equal key exists — `note: gate verdict reused from cache (key …)` on stderr — else
/// computed and stored (best effort). The analytic proofs always re-run; the cache
/// replaces the kernel proofs and the insertion search only.
pub fn gate_verdict(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
) -> (
    datum_core::joint::JointReport,
    Vec<(usize, datum_core::insertion::InsertionOrder)>,
) {
    if design.joints.is_empty() {
        return (datum_core::joint::JointReport::default(), Vec::new());
    }
    let cache = gate_cache::GateCache::from_env();
    let key = cache
        .as_ref()
        .map(|_| gate_cache::cache_key(design, roots, &kernel_version()));
    if let (Some(c), Some(k)) = (&cache, &key) {
        if let Some(v) = c.load(k) {
            let mut report = joint_report_with(design, roots, Some(v.kernel.clone()));
            // Used only when the stored kernel proofs are this design's, row for row.
            if report.kernel_proofs() == v.kernel {
                for (scope, order) in &v.orders {
                    report.apply_insertion_in(order, *scope);
                }
                report::note(format_args!(
                    "gate verdict reused from cache (key {})",
                    k.hex
                ));
                return (report, v.orders);
            }
        }
    }
    let mut report = joint_report(design, roots);
    let orders = joint_orders(design, roots, &mut report, None);
    if let (Some(c), Some(k)) = (&cache, &key) {
        let verdict = gate_cache::Verdict {
            kernel: report.kernel_proofs(),
            orders: orders.clone(),
        };
        if let Err(e) = c.store(k, &verdict) {
            report::note(format_args!("the gate verdict could not be cached: {e}"));
        }
    }
    (report, orders)
}

/// The collision-free insertion order of every DELIVERABLE with retained joints (the
/// assembly motion their `assembleable` proofs assume: a keyed joint's turn, a snap
/// joint's push through its certified interference), each solved over that
/// deliverable's own graph ([`datum_core::joint::JointReport::scopes`]) and folded into
/// its rows. `known` is an order already solved over a graph (`datum assembly`'s), reused
/// for the deliverable with that graph. Empty when no joint joins two parts. A deliverable with
/// springs and no order at its own pose among the emitted `roots` takes the order of the pose
/// it is put together in ([`mounting_pose::settle`]).
pub fn joint_orders(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    report: &mut datum_core::joint::JointReport,
    known: Option<(
        &datum_core::assembly::AssemblyGraph,
        &datum_core::insertion::InsertionOrder,
    )>,
) -> Vec<(usize, datum_core::insertion::InsertionOrder)> {
    let uncertified = uncertified_joints(report);
    let mut out = Vec::new();
    for scope in report.jointed_scopes() {
        let Some(js) = report.scopes.get(scope) else {
            continue;
        };
        let graph = &js.graph;
        let order = match known {
            Some((g, o)) if g == graph => o.clone(),
            _ => {
                // The deliverable's own lowering: the design scoped to it.
                let mut design = datum_core::joint::scoped_design(design, js.root);
                if design.order_policy == Some(datum_core::insertion::OrderPolicy::Skip) {
                    design.to_mut().order_policy = None;
                }
                let solved = datum_core::assembly::solve(&design, graph);
                // Printed screws / mechanism joints: the order is searched on the CHECK
                // VIEW (threads as cylinders, screwed parts as their turn envelopes), the
                // very view `datum assembly`'s own search uses, so the gate, the assembly
                // report and the cached verdict describe one view (the poses stay the
                // real design's, as there).
                let checked;
                let view: &datum_core::ir::Design = if datum_core::mounting::applies(&design) {
                    checked = datum_core::mechanism::check_view(&design);
                    &checked
                } else {
                    &design
                };
                if std::env::var("DATUM_JOINT_KERNEL").is_ok_and(|v| v == "off") {
                    let mut backend = datum_core::geom::StubBackend::new();
                    datum_core::insertion::solve_order_with(
                        view,
                        graph,
                        &solved,
                        &mut backend,
                        &uncertified,
                    )
                } else {
                    insertion_order_with(view, graph, &solved, &uncertified)
                }
            }
        };
        out.push((scope, order));
    }
    if !std::env::var("DATUM_JOINT_KERNEL").is_ok_and(|v| v == "off") {
        let roots: Vec<_> = roots.iter().copied().map(Some).collect();
        let own = out.clone();
        let root_of = |scope: usize| report.scopes.get(scope).and_then(|s| s.root);
        for (scope, order) in &mut out {
            let root = root_of(*scope);
            let Some(index) = roots.iter().position(|r| *r == root) else {
                continue;
            };
            let this = std::mem::take(order);
            *order = mounting_pose::settle(design, &roots, index, this, &uncertified, |k| {
                let of = |(s, _): &&(usize, _)| root_of(*s) == roots[k];
                own.iter().find(of).map(|(_, o)| o.clone())
            });
        }
    }
    for (scope, order) in &out {
        report.apply_insertion_in(order, *scope);
    }
    out
}

/// The joint connectors whose features were ALTERED in their parts (`intact` FAIL):
/// review 9 — no certified insertion interference stands on such geometry.
pub fn uncertified_joints(report: &datum_core::joint::JointReport) -> Vec<usize> {
    report
        .rows
        .iter()
        .filter(|r| r.altered())
        .map(|r| r.site.connector)
        .collect()
}

/// The verdict of a jointed design's insertion order on the proof lattice, with its
/// diagnostic: proven that there is no order → `E0737` (FAIL), none found or unmeasured → `W0721`
/// (INDETERMINATE).
///
/// Over every jointed deliverable's order ([`joint_orders`]): the worst verdict, one
/// diagnostic per deliverable that is not a pass (at its first joint).
pub fn insertion_verdict(
    report: &datum_core::joint::JointReport,
    orders: &[(usize, datum_core::insertion::InsertionOrder)],
) -> (datum_core::discharge::Status, Vec<datum_core::Diagnostic>) {
    let mut status = datum_core::discharge::Status::Pass;
    let mut diags = Vec::new();
    for (scope, o) in orders {
        let Some(first) = report.rows.iter().find(|r| r.site.scope == *scope) else {
            continue;
        };
        let (s, d) = order_verdict(first, o);
        status = datum_core::joint::worst(status, s);
        diags.extend(d);
    }
    (status, diags)
}

/// One deliverable's insertion verdict (see [`insertion_verdict`]), located at `first`.
pub fn order_verdict(
    first: &datum_core::joint::JointRow,
    o: &datum_core::insertion::InsertionOrder,
) -> (datum_core::discharge::Status, Vec<datum_core::Diagnostic>) {
    use datum_core::discharge::Status;
    // (W6b) A ride's chain decided it: its own localized codes (E0763–E0767 / W0750), not
    // a generic blocked-joint E0737.
    if !o.is_ordered() && !o.chain_diagnostics.is_empty() {
        return (o.status(), o.chain_diagnostics.clone());
    }
    if o.has_no_order() {
        let d = datum_core::Diagnostic::error(
            format!(
                "the jointed assembly cannot be put together: {} — a joint's assembly motion \
                 (the snap push / the keyed turn and push) is blocked, so its `assembleable` \
                 proof does not hold in this design",
                o.detail
            ),
            first.site.span,
        )
        .with_code("E0737");
        (Status::Fail, vec![d])
    } else if o.is_indeterminate() {
        let d = datum_core::Diagnostic::warning(
            format!(
                "the jointed assembly's insertion order is INDETERMINATE: {}",
                o.detail
            ),
            first.site.span,
        )
        .with_code("W0721");
        (Status::Indeterminate, vec![d])
    } else {
        (Status::Pass, Vec::new())
    }
}

/// Every retained joint's proofs (analytic + kernel) against the best available
/// backend: OCCT under the `occt` feature, else the stub (kernel proofs INDETERMINATE —
/// never a silent pass).
///
/// `DATUM_JOINT_KERNEL=off` forces the stub for the kernel half (a diagnostic knob: the
/// kernel proofs then read INDETERMINATE — exit 3 before a write — never a pass).
///
/// `DATUM_JOINT_MEMO=off` proves every joint on its own instead of reusing the verdict of
/// a structurally identical joint (the verdicts are identical; a debugging knob).
///
/// `roots` are the emitted deliverables: each joint is proven inside the
/// deliverable that holds it.
pub fn joint_report(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
) -> datum_core::joint::JointReport {
    joint_report_with(design, roots, None)
}

/// [`joint_report`] with the kernel proofs `precomputed` (the gate-verdict cache) — see
/// [`datum_core::joint::report_for_with`].
pub fn joint_report_with(
    design: &datum_core::ir::Design,
    roots: &[datum_core::ir::ShapeId],
    precomputed: Option<Vec<datum_core::joint::KernelProof>>,
) -> datum_core::joint::JointReport {
    let options = datum_core::joint::KernelOptions {
        memo: !std::env::var("DATUM_JOINT_MEMO").is_ok_and(|v| v == "off"),
    };
    if std::env::var("DATUM_JOINT_KERNEL").is_ok_and(|v| v == "off") {
        let mut backend = datum_core::geom::StubBackend::new();
        return datum_core::joint::report_for_with(
            design,
            roots,
            &mut backend,
            options,
            precomputed,
        );
    }
    #[cfg(feature = "occt")]
    let mut backend = datum_occt::OcctBackend::new();
    #[cfg(not(feature = "occt"))]
    let mut backend = datum_core::geom::StubBackend::new();
    datum_core::joint::report_for_with(design, roots, &mut backend, options, precomputed)
}

/// D13 enforcement of a computed joint report: render the kernel diagnostics (the
/// analytic ones were reported by the compile), print one verdict line per joint
/// (unless `table_printed`), and decide: any FAIL → exit 1; any INDETERMINATE → exit 3
/// unless `--allow-indeterminate`; else admit the write.
pub fn joint_gate(
    report: &datum_core::joint::JointReport,
    orders: &[(usize, datum_core::insertion::InsertionOrder)],
    source: &SourceMap,
    table_printed: bool,
    undecided: &Undecided,
) -> Result<(), ExitCode> {
    use datum_core::discharge::Status;
    if report.is_empty() {
        return Ok(());
    }
    let mut diags = report.kernel_diagnostics();
    let (order_status, order_diag) = insertion_verdict(report, orders);
    diags.extend(order_diag);
    report::diagnostics(&diags, source);
    if !table_printed {
        for (i, r) in report.rows.iter().enumerate() {
            report::line(format_args!(
                "joint #{i} {} `{}` ⟵ `{}`: {}",
                r.label,
                r.site.names.0,
                r.site.names.1,
                r.status().tag()
            ));
        }
        // An unjoined builder feature (W0723, reported by the compile) is INDETERMINATE.
        for line in report.unjoined_lines() {
            report::line(line);
        }
    }
    let joined = datum_core::joint::worst(report.status(), order_status);
    match joined {
        Status::Pass => Ok(()),
        Status::Fail => {
            if orders.iter().any(|(_, o)| {
                o.chain_diagnostics
                    .iter()
                    .any(|d| d.severity == datum_core::Severity::Error)
            }) {
                report::error(
                    "a ride's chain cannot be put together — nothing was written (see \
                     the errors above)",
                );
            } else {
                report::error(
                    "a retained joint failed its proofs — nothing was written (fix the \
                     joint, see the errors above)",
                );
            }
            Err(ExitCode::FAILURE)
        }
        Status::Indeterminate => {
            if undecided.lets_joint() {
                report::warning(
                    "a retained joint's proof is INDETERMINATE; writing anyway \
                     (--allow-indeterminate)",
                );
                Ok(())
            } else {
                report::error(format_args!(
                    "a retained joint's proof could not be decided (indeterminate) — \
                     nothing was written; exit {EXIT_INDETERMINATE} (pass --allow-indeterminate \
                     to write anyway)"
                ));
                Err(ExitCode::from(EXIT_INDETERMINATE))
            }
        }
    }
}
