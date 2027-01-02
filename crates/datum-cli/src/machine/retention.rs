//! Whether every part stays where it is held: a line for each claim, and a record with its numbers.

use datum_core::assembly::{claim_is_dovetail, ClaimKind};
use datum_core::discharge::Status;
use datum_core::retention::RetentionReport;
use datum_gate::records::way_out;
use serde_json::json;

use super::Machine;
use crate::report;

impl Machine<'_> {
    /// Every claim of `found`, in its order.
    pub(crate) fn retention(&self, found: &RetentionReport) {
        for r in &found.results {
            let way = way_out(r.claim.kind);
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
                let (span, value) = self.records.claim(r);
                self.record("retention", span, json!(value));
            }
        }
    }
}
