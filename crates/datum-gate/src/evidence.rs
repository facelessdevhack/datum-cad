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
    Proof,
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
    /// Keep a verdict and its points together across a cache boundary.
    pub fn take(code: ExitCode) -> Self {
        Self {
            code,
            points: report::take_open(),
        }
    }

    pub fn append(&mut self, other: Self) {
        self.code = combine_exit(self.code, other.code);
        self.points.extend(other.points);
    }

    pub fn publish(self, proven: bool) -> ExitCode {
        conclude(self.code, proven, &self.points)
    }

    fn include(&mut self, status: Status) {
        self.code = combine_exit(self.code, status_exit(status));
    }

    fn holds(
        &mut self,
        design: &Design,
        graph: &AssemblyGraph,
        source: &SourceMap,
        stage: Stage,
    ) -> retention::Support {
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
        old.unwrap_or_default().support(design, graph)
    }

    fn measure(
        &mut self,
        design: &Design,
        graph: &AssemblyGraph,
        source: &SourceMap,
        stage: Stage,
        backend: &mut impl datum_core::geom::GeometryBackend,
        support: &retention::Support,
    ) {
        for t in retention::test_links_on(design, graph, backend, support) {
            self.include(t.status);
            if t.status == Status::Pass {
                self.points.push(OpenPoint {
                    kind: if t.basis == Basis::Assumed {
                        OpenKind::Assumed
                    } else {
                        OpenKind::Tested
                    },
                    what: t.what,
                    why: Some(if t.basis == Basis::Assumed {
                        format!("{} if the assumed supports hold", t.detail)
                    } else {
                        t.detail
                    }),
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
        if matches!(stage, Stage::Assembly | Stage::Proof) {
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

fn has_holds(design: &Design) -> bool {
    design
        .mech_joints
        .iter()
        .any(|m| m.assumption.is_some() || matches!(m.kind, datum_core::ir::MechKind::Motions(_)))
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
    if !has_holds(design) {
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
        for (index, root) in scoped.into_iter().enumerate() {
            let start = review.points.len();
            let design = datum_core::joint::scoped_design(design, root);
            let graph = assembly::build_graph(&design);
            if !involved(&design, &graph) {
                continue;
            }
            let support = review.holds(&design, &graph, source, stage);
            if stage != Stage::Check {
                #[cfg(feature = "occt")]
                crate::kernel::with_check_backend(|b| {
                    review.measure(&design, &graph, source, stage, b, &support)
                });
                #[cfg(not(feature = "occt"))]
                review.measure(
                    &design,
                    &graph,
                    source,
                    stage,
                    &mut datum_core::geom::StubBackend::new(),
                    &support,
                );
            }
            if roots.len() > 1 {
                for point in &mut review.points[start..] {
                    point.what = format!("emit #{}: {}", index + 1, point.what);
                }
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
                what: if design.obligations.iter().any(|o| o.always()) {
                    format!("other collisions during the motion of {motions}. `datum assembly` checks the whole machine.")
                } else {
                    format!("the motion of {motions}. `datum verify` measures the machine as built. `datum assembly` sweeps it.")
                },
                why: None,
            });
        }
    }
    let unjoined = datum_core::unjoined::unjoined(design, roots);
    for &ci in unjoined.not_checked.union(&unjoined.joins_nothing) {
        let conn = &design.connectors[ci];
        found.points.push(OpenPoint {
            kind: OpenKind::NotChecked,
            what: format!(
                "{} #{} whose parts are not emitted together",
                conn.kind.name(),
                ci
            ),
            why: None,
        });
    }
    if (!checks.obligations && !checks.proven) || stage == Stage::Check {
        let placed = datum_core::position::judge(design, roots);
        for (i, o) in design.obligations.iter().enumerate() {
            if placed
                .get(&i)
                .is_some_and(|r| r.status != Status::Indeterminate)
            {
                continue;
            }
            found.points.push(OpenPoint {
                kind: OpenKind::NotChecked,
                what: o.description.clone(),
                why: Some("deferred requirement".into()),
            });
        }
    }
    // The ordinary check summary already gives the number deferred to post-build.
    if stage == Stage::Check
        && !report::json()
        && !report::heard()
        && !checks.proven
        && !has_holds(design)
    {
        return found.code;
    }
    found.publish(checks.proven)
}

/// Publish the points once, after a cached or a fresh check. A failure takes precedence.
pub fn conclude(code: ExitCode, proven: bool, points: &[OpenPoint]) -> ExitCode {
    report::open(points);
    if proven && !points.is_empty() {
        combine_exit(code, status_exit(Status::Indeterminate))
    } else {
        code
    }
}

pub fn mounting_open(design: &Design, graph: &AssemblyGraph) -> bool {
    let skipped = datum_core::insertion::OrderPolicy::leaves_open(design, graph);
    if skipped {
        report::not_checked("mounting order".into());
    }
    skipped
}
