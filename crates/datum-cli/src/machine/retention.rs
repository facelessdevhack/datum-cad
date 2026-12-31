//! Whether every part stays where it is held: a line for each claim, and a record with its numbers.

use datum_core::assembly::{claim_is_dovetail, ClaimKind};
use datum_core::discharge::Status;
use datum_core::retention::{ClaimResult, Passes, RetentionReport};
use datum_core::Span;
use serde_json::{json, Value};

use super::{exact, exact_all, status, Machine};
use crate::report;

impl Machine<'_> {
    /// Every claim of `found`, in its order.
    pub(crate) fn retention(&self, found: &RetentionReport) {
        for r in &found.results {
            let way = match r.claim.kind {
                ClaimKind::Lift => "lift-out",
                ClaimKind::Spin => "spin",
                ClaimKind::Axial => "slide-off",
                ClaimKind::Travel => "run-off",
            };
            let on = match r.claim.kind {
                ClaimKind::Axial => "on its pin / guide",
                ClaimKind::Travel => "along its path",
                _ if claim_is_dovetail(self.design, &r.claim) => "dovetail",
                _ => "nest",
            };
            let tag = match r.status {
                Status::Pass => "RETAINED",
                Status::Fail => "NOT RETAINED",
                Status::Indeterminate => "INDETERMINATE",
            };
            let text = format!("part #{} {on} {way} — {}", r.member, r.detail);
            report::check_on("retention", r.status, tag, text, r.basis);
            // (What passed is counted there.)
            if report::json() && !(report::brief() && r.status == Status::Pass) {
                self.claim(r, way);
            }
        }
    }

    fn claim(&self, r: &ClaimResult, way: &str) {
        let connector = self.design.connectors.get(r.claim.connector);
        let mm = |v: Option<f64>| v.map(exact);
        let mut in_the_way: Vec<usize> = r.blockers.clone();
        in_the_way.extend(r.slid.met.iter().map(|m| m.0));
        in_the_way.sort_unstable();
        in_the_way.dedup();
        let in_the_way: Vec<Value> = (in_the_way.into_iter())
            .map(|m| json!({ "part": self.name(m), "met_within_mm": mm(r.slid.meets(m)) }))
            .collect();
        let (turned, aside) = match r.slid.passes {
            Some(Passes::Turned(by)) => (Some(by.to_degrees()), false),
            Some(Passes::Aside) => (None, true),
            None => (None, false),
        };
        let value = json!({
            "part": self.name(r.member),
            "basis": r.basis.name(),
            "partner": self.name(r.claim.partner),
            "connector": connector.map(|c| c.kind.name()),
            "joint": connector.and_then(|c| c.kind.mech_joint()).map(|j| self.joint_name(j)),
            "way_out": way,
            "direction": exact_all(r.slid.aside.unwrap_or(r.claim.axis)),
            "status": status(r.status),
            "reason": r.detail,
            "held_by": r.holder.map(|m| self.name(m)),
            "in_the_way": in_the_way,
            "passes_turned_deg": mm(turned),
            "passes_aside": aside,
            "on_guide_for_mm": mm(r.slid.held),
            "off_after_mm": mm(r.slid.off.filter(|_| r.status == Status::Fail)),
            "room_mm": mm(r.slid.room.map(|room| room.play)),
            "room_deg": mm(r.slid.room.and_then(|room| room.turn).map(f64::to_degrees)),
            "open_towards": r.slid.open.map(exact_all),
            "tested_mm": mm(r.slid.tested),
            "tested_deg": mm(r.slid.turned.map(f64::to_degrees)),
        });
        self.record(
            "retention",
            connector.map_or(Span::new(0, 0), |c| c.span),
            value,
        );
    }
}
