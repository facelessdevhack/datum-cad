//! How the measured requirements of a design are told.

use datum_core::diag::SourceMap;
use datum_core::discharge::{ObligationResult, Status};
use datum_core::ir::{Design, Metric};
use serde_json::{json, Value};

use crate::told::{exact, joint_name, status, Scale};
use crate::{gaps, report};

/// Which report they stand in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Within {
    /// `datum check` and `datum verify`: nothing else was said yet.
    Verify,
    /// After the files of a build or an export, which told its warnings; and what is judged with the
    /// springs.
    Export,
    /// `datum assembly`, after everything about the machine.
    Assembly,
}

impl Within {
    /// Whether nothing is said twice: in the text of `datum assembly`, long enough without it.
    pub fn short(self) -> bool {
        self == Within::Assembly && !report::json()
    }
}

/// What the result of a machine that moves ends with ([`datum_core::motion_check::position`]).
const PLACE: &str = "; as built, with ";

/// The lines of `results`, and where the machine stood if that is the same for all of them that say
/// it. A requirement that passed is not followed by its own limit again, nor by the process if there
/// is only one.
pub fn in_short(results: &[ObligationResult]) -> (Vec<String>, Option<&str>) {
    let place = |r| -> Option<&str> {
        let r: &ObligationResult = r;
        r.detail.split_once(PLACE).map(|(_, place)| place)
    };
    let mut places: Vec<&str> = results.iter().filter_map(place).collect();
    places.dedup();
    let place = match places[..] {
        [one] => Some(one),
        _ => None,
    };
    let one_target = results.windows(2).all(|w| w[0].target == w[1].target);
    let lines = results.iter().map(|r| {
        let detail = match place {
            Some(_) => r.detail.split(PLACE).next().unwrap_or(&r.detail),
            None => &r.detail,
        };
        let limit = detail.find(" satisfies required ");
        let detail = match limit.filter(|_| r.status == Status::Pass) {
            Some(at) => {
                let (said, rest) = detail.split_at(at);
                let more = rest.find("; ").map_or("", |k| &rest[k..]);
                format!("{said}{more}")
            }
            None => detail.to_string(),
        };
        let target = if one_target {
            String::new()
        } else {
            format!(" [{}]", r.target)
        };
        format!("{}{target} — {detail}", r.description)
    });
    (lines.collect(), place)
}

/// The numbers of a requirement about the place of a part, for `--json`.
pub fn place_record(design: &Design, source: &SourceMap, r: &ObligationResult) {
    let Some(found) = r.placed.as_ref().filter(|_| report::json()) else {
        return;
    };
    let turns = matches!(r.metric, Some(Metric::FrameAngle(_)));
    let own = |v: Option<f64>| v.map(|v| exact(if turns { v.to_degrees() } else { v }));
    let drives: Vec<Value> = (found.at.iter())
        .map(|&(j, q)| {
            let scale = Scale::of(design, j);
            json!({ "drive": joint_name(design, j), "value": scale.value(q), "unit": scale.unit() })
        })
        .collect();
    let travel = found.over.map(|(j, (lo, hi))| {
        let scale = Scale::of(design, j);
        json!({
            "drive": joint_name(design, j),
            "from": scale.value(lo),
            "to": scale.value(hi),
            "unit": scale.unit(),
        })
    });
    let value = json!({
        "requirement": r.description,
        "basis": requirement_basis(design,r).name(),
        "assembly_number": found.emit,
        "status": status(r.status),
        "reason": (r.status != Status::Pass).then_some(&r.detail),
        "value": own(found.value),
        "bound": own(found.bound),
        "comparison": found.op.symbol(),
        "limit": own(r.threshold),
        "unit": if turns { "deg" } else { "mm" },
        "at": drives,
        "whole_travel": travel,
    });
    report::record("place_requirement", Some((source, r.span)), value);
}

/// `ways`: what was seen on the way of the requirements of `design`, if `report` has a result for each
/// of them, in their order; else empty.
pub fn print_obligation_results(
    design: &datum_core::ir::Design,
    report: &datum_core::discharge::DischargeReport,
    source: &SourceMap,
    within: Within,
    ways: &[gaps::Way],
) {
    // Render each obligation result as a localized diagnostic (caret at the
    // predicate). A hard FAIL is an error, indeterminate a warning, pass a note.
    let diags = obligation_diagnostics(design, report);
    report::diagnostics(&diags, source);

    // A deterministic, machine-readable per-obligation summary on stdout.
    let full = |r: &datum_core::discharge::ObligationResult| {
        format!("{} [{}] — {}", r.description, r.target, r.detail)
    };
    let (lines, place) = if within.short() {
        in_short(&report.results)
    } else {
        (report.results.iter().map(full).collect(), None)
    };
    for (i, (r, text)) in report.results.iter().zip(lines).enumerate() {
        let on_the_way = match design.obligations.get(i) {
            Some(o) if !ways.is_empty() => gaps::Way::under(ways, o),
            _ => Vec::new(),
        };
        let mut basis = on_the_way.iter().map(|w| w.basis).max().unwrap_or_default();
        basis = basis.and(requirement_basis(design, r));
        report::requirement(r, text, gaps::Way::records(&on_the_way), basis);
        for line in gaps::Way::lines(&on_the_way) {
            report::line(format_args!("  gap: {line}"));
        }
        place_record(design, source, r);
    }
    report::line(format_args!(
        "obligations: {} passed, {} failed, {} indeterminate{}",
        report.passed(),
        report.failed(),
        report.indeterminate(),
        place.map_or(String::new(), |at| {
            let others = report.results.iter().any(|r| r.placed.is_some());
            let but = if others {
                " where no position is said"
            } else {
                ""
            };
            format!("; as built{but}, with {at}")
        })
    ));
    report::open(&open_points(report));
}

pub fn open_points(
    report: &datum_core::discharge::DischargeReport,
) -> Vec<datum_core::basis::OpenPoint> {
    report
        .results
        .iter()
        .filter_map(|r| r.computed.as_ref()?.open.clone())
        .collect()
}

pub fn requirement_basis(design: &Design, r: &ObligationResult) -> datum_core::basis::Basis {
    let basis = r
        .computed
        .as_ref()
        .and_then(|c| c.basis)
        .unwrap_or_default();
    let mut basis = basis;
    if !design.couples.is_empty() {
        let measured = design.obligations.iter().filter(|o| {
            !o.always()
                && (o.span == r.span
                    || o.measurements().any(|p| {
                        p.span == r.span
                            || p.metric
                                .position()
                                .is_some_and(|id| r.metric.and_then(Metric::position) == Some(id))
                    }))
        });
        for obligation in measured {
            for &root in &design.manufacturing.assemblies {
                let graph = datum_core::assembly::build_graph_for(design, root);
                if datum_core::mechanism::couple::in_assembly(design, &graph)
                    .next()
                    .is_none()
                {
                    continue;
                }
                let support =
                    datum_core::retention::RetentionReport::default().support(design, &graph);
                for p in obligation.measurements() {
                    basis = basis.and(support.measurement(design, &graph, p));
                }
            }
        }
    }
    basis.and(match r.metric {
        Some(datum_core::ir::Metric::StopReaction(site)) => {
            crate::spring_report::reaction_basis(design, site)
        }
        _ => datum_core::basis::Basis::Proven,
    })
}

/// No basis is claimed for a calculation without a measurement.
pub fn basis_name(r: &ObligationResult, basis: datum_core::basis::Basis) -> Option<&'static str> {
    if r.status != Status::Pass
        && basis == datum_core::basis::Basis::Proven
        && r.computed.as_ref().is_some_and(|c| c.basis.is_none())
    {
        None
    } else {
        Some(basis.name())
    }
}

/// Map a discharge report's per-obligation results to localized diagnostics so
/// the predicate gets an ariadne caret: FAIL -> error, INDETERMINATE -> warning,
/// PASS -> note. Deterministic (results are already in IR order).
fn obligation_diagnostics(
    design: &Design,
    report: &datum_core::discharge::DischargeReport,
) -> Vec<datum_core::Diagnostic> {
    use datum_core::discharge::Status;
    use datum_core::Diagnostic;

    let mut out: Vec<Diagnostic> = Vec::new();
    for r in &report.results {
        let basis = requirement_basis(design, r);
        let msg = if basis == datum_core::basis::Basis::Proven || r.computed.is_some() {
            r.detail.clone()
        } else {
            format!("{} if the listed supports hold: {}", basis.tag(), r.detail)
        };
        // A FEM result carries its own code (W4b): `E08xx` for a defective load case,
        // `W08xx` for an unmeasured one.
        let d = match r.status {
            Status::Fail => Diagnostic::error(msg, r.span).with_code(r.code.unwrap_or("D0001")),
            Status::Indeterminate => {
                Diagnostic::warning(msg, r.span).with_code(r.code.unwrap_or("D0002"))
            }
            Status::Pass => Diagnostic::note(msg, r.span).with_code("D0003"),
        };
        // Several obligations on one defective / unmeasured load case: report it once.
        if r.code.is_some() && out.contains(&d) {
            continue;
        }
        out.push(d);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::Span;

    fn result(status: Status, target: &str, detail: &str) -> ObligationResult {
        ObligationResult {
            status,
            description: "clearance(a, b) >= 1mm".into(),
            target: target.into(),
            measured: None,
            threshold: None,
            metric: None,
            detail: detail.into(),
            span: Span::new(0, 0),
            code: None,
            placed: None,
            range: None,
            computed: None,
        }
    }

    // Value: protects=the short form drops only what stands in the line already or is said once for
    // all; fails_when=a failure loses its limit, two places of the machine are told as one, a rest
    // after the limit or a second process is lost; why_new=the short form is new; seam=in_short
    #[test]
    fn only_what_is_said_already_is_left_out() {
        let ok = "measured clearance 2mm satisfies required >= 1mm";
        let bad = "measured clearance 0.5mm < required 1mm";
        let at = |detail: &str, q: &str| format!("{detail}{PLACE}rail #0 at {q}");
        let all = [
            result(Status::Pass, "fdm", &at(ok, "0mm")),
            result(Status::Fail, "fdm", &at(bad, "0mm")),
            result(Status::Pass, "fdm", ok),
        ];
        let (lines, place) = in_short(&all);
        assert_eq!(place, Some("rail #0 at 0mm"));
        assert_eq!(
            lines,
            [
                "clearance(a, b) >= 1mm — measured clearance 2mm",
                "clearance(a, b) >= 1mm — measured clearance 0.5mm < required 1mm",
                "clearance(a, b) >= 1mm — measured clearance 2mm",
            ]
        );
        let two = [
            result(Status::Pass, "fdm", &at(ok, "0mm")),
            result(
                Status::Pass,
                "sls",
                &format!("{ok}; for its infill{PLACE}rail #1 at 3mm"),
            ),
        ];
        let (lines, place) = in_short(&two);
        assert_eq!(place, None);
        assert_eq!(
            lines,
            [
                "clearance(a, b) >= 1mm [fdm] — measured clearance 2mm; as built, with rail #0 at 0mm",
                "clearance(a, b) >= 1mm [sls] — measured clearance 2mm; for its infill; as built, \
                 with rail #1 at 3mm",
            ]
        );
    }
}
