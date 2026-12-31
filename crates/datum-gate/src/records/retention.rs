//! One record for each way a part could leave what holds it.

use datum_core::assembly::ClaimKind;
use datum_core::discharge::Status;
use datum_core::retention::{ClaimResult, Passes};
use datum_core::Span;

use super::{exact, exact_all, status, Records, RetentionClaim, RetentionObstacle};

pub fn way_out(kind: ClaimKind) -> &'static str {
    match kind {
        ClaimKind::Lift => "lift-out",
        ClaimKind::Spin => "spin",
        ClaimKind::Axial => "slide-off",
        ClaimKind::Travel => "run-off",
    }
}

impl Records<'_> {
    pub fn claim(&self, r: &ClaimResult) -> (Span, RetentionClaim) {
        let connector = self.design.connectors.get(r.claim.connector);
        let mm = |v: Option<f64>| v.map(exact);
        let mut in_the_way: Vec<usize> = r.blockers.clone();
        in_the_way.extend(r.slid.met.iter().map(|m| m.0));
        in_the_way.sort_unstable();
        in_the_way.dedup();
        let in_the_way: Vec<RetentionObstacle> = (in_the_way.into_iter())
            .map(|m| RetentionObstacle {
                part: self.name(m),
                met_within_mm: mm(r.slid.meets(m)),
            })
            .collect();
        let (turned, aside) = match r.slid.passes {
            Some(Passes::Turned(by)) => (Some(by.to_degrees()), false),
            Some(Passes::Aside) => (None, true),
            None => (None, false),
        };
        let value = RetentionClaim {
            basis: r.basis.name().into(),
            part: self.name(r.member),
            partner: self.name(r.claim.partner),
            connector: connector.map(|c| c.kind.name().into()),
            joint: connector
                .and_then(|c| c.kind.mech_joint())
                .map(|j| self.joint_name(j)),
            way_out: way_out(r.claim.kind).into(),
            direction: exact_all(r.slid.aside.unwrap_or(r.claim.axis)),
            status: status(r.status),
            reason: r.detail.clone(),
            held_by: r.holder.map(|m| self.name(m)),
            in_the_way,
            passes_turned_deg: mm(turned),
            passes_aside: aside,
            on_guide_for_mm: mm(r.slid.held),
            off_after_mm: mm(r.slid.off.filter(|_| r.status == Status::Fail)),
            room_mm: mm(r.slid.room.map(|room| room.play)),
            room_deg: mm(r.slid.room.and_then(|room| room.turn).map(f64::to_degrees)),
            open_towards: r.slid.open.map(exact_all),
            tested_mm: mm(r.slid.tested),
            tested_deg: mm(r.slid.turned.map(f64::to_degrees)),
        };
        (connector.map_or(Span::new(0, 0), |c| c.span), value)
    }
}
