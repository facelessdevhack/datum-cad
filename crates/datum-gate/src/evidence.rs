//! The same open points for a command, a replayed verdict and a caller of the library.

use crate::verdict_cache::{self, Digest, Outcome, Unit};
use crate::{combine_exit, report, status_exit};
use datum_core::assembly::{self, AssemblyGraph};
use datum_core::basis::{Basis, OpenKind, OpenPoint};
use datum_core::diag::{Diagnostic, SourceMap};
use datum_core::discharge::Status;
use datum_core::ir::{ConnectorKind, Design, ShapeId};
use datum_core::retention::{self, RetentionReport};
use std::process::ExitCode;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    Check,
    Verify,
    Assembly,
    Write,
}

pub struct Review {
    pub code: ExitCode,
    pub points: Vec<OpenPoint>,
}

impl Default for Review {
    fn default() -> Self {
        Self {
            code: ExitCode::SUCCESS,
            points: Vec::new(),
        }
    }
}

impl Outcome for Review {
    fn encode(&self) -> Option<Vec<u8>> {
        let mut bytes = self.code.encode()?;
        bytes.extend(serde_json::to_vec(&self.points).ok()?);
        Some(bytes)
    }
    fn decode(bytes: &[u8]) -> Option<Self> {
        let (first, rest) = bytes.split_first()?;
        Some(Self {
            code: ExitCode::decode(&[*first])?,
            points: serde_json::from_slice(rest).ok()?,
        })
    }
}

impl Review {
    fn include(&mut self, status: Status) {
        self.code = combine_exit(self.code, status_exit(status));
    }

    fn holds(&mut self, design: &Design, graph: &AssemblyGraph, source: &SourceMap, stage: Stage) {
        let mut old = None;
        for e in &graph.edges {
            let ci = e.connector;
            let conn = &design.connectors[ci];
            let Some(j) = conn.kind.mech_joint() else {
                continue;
            };
            let link = matches!(conn.kind, ConnectorKind::Motions { .. });
            let what = || {
                format!(
                    "{} `{}` / `{}`",
                    conn.kind.name(),
                    design.interfaces[conn.a].face.name,
                    design.interfaces[conn.b].face.name
                )
            };
            let Some(why) = retention::assumption(design, ci) else {
                if link && stage == Stage::Check {
                    self.points.push(OpenPoint {
                        kind: OpenKind::NotChecked,
                        what: what(),
                        why: Some("run datum assembly to test the hold".into()),
                    });
                }
                continue;
            };
            if !link && stage != Stage::Check {
                let proof: &RetentionReport = old.get_or_insert_with(|| {
                    let solved = assembly::solve(design, graph);
                    crate::kernel::loose_report(design, graph, &solved, &[]).1
                });
                let claims = proof
                    .results
                    .iter()
                    .filter(|r| r.claim.connector == ci)
                    .map(|r| (r.status, r.basis));
                let rests = proof
                    .rests
                    .iter()
                    .filter(|r| r.connector == ci)
                    .map(|r| (r.status, r.basis));
                let mut needed = false;
                let mut failed = false;
                for (status, basis) in claims.chain(rests) {
                    self.include(status);
                    needed |= basis == Basis::Assumed;
                    failed |= status != Status::Pass;
                }
                if failed {
                    if stage != Stage::Assembly {
                        report::diagnostics(
                            &retention::retention_diagnostics(design, proof),
                            source,
                        );
                    }
                    continue;
                }
                if !needed {
                    let warning = Diagnostic::warning(
                        format!(
                            "the assumption for {} is not needed: the joint holds without it",
                            what()
                        ),
                        design.mech_joints[j].span,
                    )
                    .with_code("W0635");
                    report::diagnostics(&[warning], source);
                    continue;
                }
            }
            self.points.push(OpenPoint {
                kind: OpenKind::Assumed,
                what: what(),
                why: Some(why.to_owned()),
            });
        }
    }

    fn measure(
        &mut self,
        design: &Design,
        graph: &AssemblyGraph,
        source: &SourceMap,
        stage: Stage,
        backend: &mut impl datum_core::geom::GeometryBackend,
    ) {
        for t in retention::test_links(design, graph, backend) {
            self.include(t.status);
            if t.status == Status::Pass {
                self.points.push(OpenPoint {
                    kind: OpenKind::Tested,
                    what: t.what,
                    why: Some(t.detail),
                });
            } else {
                let span = design.connectors[t.connector].span;
                let text = format!("{}: {}", t.what, t.detail);
                let d = if t.status == Status::Fail {
                    Diagnostic::error(text, span).with_code("E0638")
                } else {
                    Diagnostic::warning(text, span).with_code("W0636")
                };
                report::diagnostics(&[d], source);
            }
        }
        if stage == Stage::Assembly {
            return;
        }
        let view = datum_core::mechanism::check_view(design);
        let pairs = datum_core::assembly_collision::check_collisions_in_view(
            &view,
            design,
            graph,
            backend,
            datum_core::assembly_collision::PairFilter::BoundingBox,
        );
        if pairs.has_collision() {
            report::error("the assembly has colliding parts");
            self.include(Status::Fail);
        } else if pairs.indeterminate() > 0 {
            report::warning("could not measure every part pair");
            self.include(Status::Indeterminate);
        }
        if design
            .mech_joints
            .iter()
            .any(|m| m.range.is_some() || m.additional.iter().any(|c| c.range.is_some()))
        {
            let motion =
                datum_core::motion_check::check_motion_in_view(&view, design, graph, backend);
            self.include(motion.status());
            if motion.status() != Status::Pass {
                crate::sweeps::print_motion(design, graph, &motion, 0);
            }
        }
    }
}

fn involved(design: &Design, graph: &AssemblyGraph) -> bool {
    graph.edges.iter().any(|e| {
        let c = &design.connectors[e.connector];
        matches!(c.kind, ConnectorKind::Motions { .. })
            || retention::assumption(design, e.connector).is_some()
    })
}

/// Measure before deciding whether an open point may pass, including after a cache hit.
pub fn review(design: &Design, roots: &[ShapeId], source: &SourceMap, stage: Stage) -> Review {
    if !design
        .mech_joints
        .iter()
        .any(|m| m.assumption.is_some() || matches!(m.kind, datum_core::ir::MechKind::Motions(_)))
    {
        return Review::default();
    }
    let digest = (stage != Stage::Check)
        .then(|| Digest::of(design, source))
        .flatten();
    let unit = Unit::new(
        "holds",
        "link and assumption checks".into(),
        digest.as_ref(),
        &(roots, stage),
    );
    verdict_cache::run(unit.as_ref(), || {
        let mut review = Review::default();
        let scoped = if roots.is_empty() {
            vec![None]
        } else {
            roots.iter().copied().map(Some).collect()
        };
        for root in scoped {
            let design = datum_core::joint::scoped_design(design, root);
            let graph = assembly::build_graph(&design);
            if !involved(&design, &graph) {
                continue;
            }
            review.holds(&design, &graph, source, stage);
            if stage != Stage::Check {
                #[cfg(feature = "occt")]
                crate::kernel::with_check_backend(|b| {
                    review.measure(&design, &graph, source, stage, b)
                });
                #[cfg(not(feature = "occt"))]
                review.measure(
                    &design,
                    &graph,
                    source,
                    stage,
                    &mut datum_core::geom::StubBackend::new(),
                );
            }
        }
        review
    })
}

pub fn assess(
    design: &Design,
    roots: &[ShapeId],
    source: &SourceMap,
    stage: Stage,
    checks: crate::gate::Checks,
) -> ExitCode {
    let mut found = review(design, roots, source, stage);
    if stage == Stage::Verify {
        let skipped = |d: &Design, g: &AssemblyGraph| {
            !involved(d, g) && !crate::spring_report::measured_at_all(d, g)
        };
        if let Some(motions) =
            datum_core::motion_check::position::motions_text(design, roots, skipped)
        {
            found.points.push(OpenPoint {
                kind: OpenKind::NotChecked,
                what: format!("the motion of {motions}. `datum verify` measures the machine as built. `datum assembly` sweeps it."),
                why: None,
            });
        }
    }
    if stage != Stage::Check || checks.proven {
        let count = datum_core::unjoined::unjoined(design, roots)
            .not_checked
            .len();
        if count > 0 {
            found.points.push(OpenPoint {
                kind: OpenKind::NotChecked,
                what: format!("{count} connector(s) whose parts are not emitted together"),
                why: None,
            });
        }
    }
    if !checks.obligations || (checks.proven && stage == Stage::Check) {
        let count = design
            .obligations
            .len()
            .saturating_sub(crate::gate::placed(design, roots).results.len());
        if count > 0 {
            found.points.push(OpenPoint {
                kind: OpenKind::NotChecked,
                what: format!("{count} deferred requirement(s)"),
                why: None,
            });
        }
    }
    if checks.proven {
        if !found.points.is_empty() {
            found.include(Status::Indeterminate);
        }
        if checks.obligations && matches!(stage, Stage::Write | Stage::Assembly) {
            found.code = combine_exit(found.code, clearance(design, roots, source));
        }
    }
    report::open(&found.points);
    found.code
}

fn clearance(design: &Design, roots: &[ShapeId], source: &SourceMap) -> ExitCode {
    use datum_core::ir::Metric;
    let ordinary = |o: &datum_core::ir::Obligation| {
        o.predicate
            .as_ref()
            .is_some_and(|p| matches!(p.metric, Metric::Clearance | Metric::Interference))
    };
    if !design.obligations.iter().any(ordinary) {
        return ExitCode::SUCCESS;
    }
    let mut view = design.clone();
    view.obligations.retain(ordinary);
    let options = datum_core::discharge::DischargeOptions::on_emitted(roots.to_vec());
    #[cfg(feature = "occt")]
    let measured = crate::kernel::with_check_backend(|b| {
        datum_core::discharge::discharge_with_check_view(&view, b, &options)
    });
    #[cfg(not(feature = "occt"))]
    let measured = datum_core::discharge::discharge_with_check_view(
        &view,
        &mut datum_core::geom::StubBackend::new(),
        &options,
    );
    if measured.status() != Status::Pass {
        crate::requirements::print_obligation_results(
            &view,
            &measured,
            source,
            crate::requirements::Within::Export,
            &[],
        );
    }
    status_exit(measured.status())
}
