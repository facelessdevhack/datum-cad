//! How the measured requirements of a design are told.

use datum_core::diag::SourceMap;
use datum_core::discharge::{ObligationResult, Status};
use datum_core::ir::{Design, Metric};
use serde_json::{json, Value};

use crate::machine::{exact, joint_name, status, Scale};
use crate::report;

/// Which report they stand in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Within {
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
    pub(crate) fn short(self) -> bool {
        self == Within::Assembly && !crate::report::json()
    }
}

/// What the result of a machine that moves ends with ([`datum_core::motion_check::position`]).
const PLACE: &str = "; as built, with ";

/// The lines of `results`, and where the machine stood if that is the same for all of them that say
/// it. A requirement that passed is not followed by its own limit again, nor by the process if there
/// is only one.
pub(crate) fn in_short(results: &[ObligationResult]) -> (Vec<String>, Option<&str>) {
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
pub(crate) fn place_record(design: &Design, source: &SourceMap, r: &ObligationResult) {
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
