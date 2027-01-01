//! The insertion orders of a program's emitted deliverables, and the mounting pose of one that
//! is not put together at the pose it is emitted at ([`datum_core::mounting_pose`]).
//!
//! Every command settles a deliverable's order here (`datum assembly`, the spring checks of
//! `verify` / `export` / `build`, the joint gate), so they reach the same verdict. The search
//! of a deliverable runs at most once per [`Orders`]: a pose that is mounted as another emitted
//! one waits for that one's search instead of repeating it.

use std::sync::OnceLock;

use datum_core::insertion::InsertionOrder;
use datum_core::ir::{Design, ShapeId};
use datum_core::joint::JointReport;
use datum_core::mounting_pose::{self, Deliverable};

/// The order `own` of deliverable `index` of `roots`, or, when it is no order and the
/// deliverable has springs, the order of the pose it is put together in: first another emitted
/// pose of the same machine (its own order is `of(k)`, asked only of one this pose is reached
/// from), then the deliverable's own pose set back onto its stops, searched with the same
/// `uncertified` joints. `own` when there is no such pose: with its proof that there is no order
/// only where each pose has one.
pub fn settle(
    design: &Design,
    roots: &[Option<ShapeId>],
    index: usize,
    own: InsertionOrder,
    uncertified: &[usize],
    of: impl Fn(usize) -> Option<InsertionOrder>,
) -> InsertionOrder {
    if own.is_ordered() || design.spring_sites.is_empty() {
        return own;
    }
    let Some(&root) = roots.get(index) else {
        return own;
    };
    let here = Deliverable::new(design, root);
    if !here.has_springs() {
        return own;
    }
    let mut may_go_together = false;
    for (k, &other) in roots.iter().enumerate() {
        if other == root {
            continue;
        }
        let there = Deliverable::new(design, other);
        let Some(pose) = mounting_pose::reached_from(&here, &there, k + 1) else {
            continue;
        };
        let found = of(k);
        may_go_together |= !found.as_ref().is_some_and(InsertionOrder::has_no_order);
        let ordered = found.filter(|o| o.is_ordered() && o.mounting_pose.is_none());
        if let Some(order) = ordered {
            return mounting_pose::mounted_in(&order, pose);
        }
    }
    let own = |may_go_together| match may_go_together {
        true => own.not_in_every_pose(),
        false => own,
    };
    let Some(pose) = mounting_pose::home(&here) else {
        return own(may_go_together);
    };
    let back = mounting_pose::set_back(&here.design, pose.joint, pose.at);
    let solved = datum_core::assembly::solve(&back, &here.graph);
    let check = datum_core::mechanism::check_view(&back);
    let order = crate::insertion_order_with(&check, &here.graph, &solved, uncertified);
    if order.is_ordered() {
        mounting_pose::mounted_in(&order, pose)
    } else {
        own(may_go_together || !order.has_no_order())
    }
}

/// The orders of the emitted `roots` of one design under the gate's joint report.
pub struct Orders<'a> {
    design: &'a Design,
    roots: Vec<Option<ShapeId>>,
    joints: &'a JointReport,
    /// The gate's orders of the jointed deliverables, already settled ([`crate::joint_orders`]).
    gate: &'a [(usize, InsertionOrder)],
    /// Each root's own search, once it ran.
    own: Vec<OnceLock<InsertionOrder>>,
}

impl<'a> Orders<'a> {
    /// `roots`: the emitted shapes in emit order; empty: the design's inferred root alone.
    pub fn new(
        design: &'a Design,
        roots: &[ShapeId],
        joints: &'a JointReport,
        gate: &'a [(usize, InsertionOrder)],
    ) -> Self {
        let roots: Vec<Option<ShapeId>> = if roots.is_empty() {
            vec![None]
        } else {
            roots.iter().copied().map(Some).collect()
        };
        Orders {
            design,
            own: roots.iter().map(|_| OnceLock::new()).collect(),
            roots,
            joints,
            gate,
        }
    }

    /// The number of `root` among the emitted ones (its first emit).
    pub fn index(&self, root: Option<ShapeId>) -> Option<usize> {
        self.roots.iter().position(|r| *r == root)
    }

    /// The settled order of deliverable `index` ([`settle`]); `search` is its own search, not
    /// called when another deliverable already asked for it.
    pub fn order(&self, index: usize, search: impl FnOnce() -> InsertionOrder) -> InsertionOrder {
        let Some(cell) = self.own.get(index) else {
            return search();
        };
        let own = cell.get_or_init(search).clone();
        let uncertified = self.uncertified(index);
        settle(self.design, &self.roots, index, own, &uncertified, |k| {
            self.own_of(k)
        })
    }

    /// The joints the search of deliverable `index` leaves uncertified.
    pub fn uncertified(&self, index: usize) -> Vec<usize> {
        let root = self.roots.get(index).copied().flatten();
        crate::uncertified_joints(&self.joints.for_deliverable(root, false))
    }

    /// The own order of deliverable `k`: the gate's, else its search, run here when its own
    /// check has not started it (else waited for). `None`: there is no such deliverable.
    fn own_of(&self, k: usize) -> Option<InsertionOrder> {
        let (cell, &root) = (self.own.get(k)?, self.roots.get(k)?);
        let order = cell.get_or_init(|| {
            let d = Deliverable::new(self.design, root);
            let gate = self.gate_order(root, &d.graph).cloned();
            gate.unwrap_or_else(|| self.search(k, &d))
        });
        Some(order.clone())
    }

    /// The settled order of deliverable `index` for who has nothing of it yet: the gate's, else
    /// searched here. `None`: there is no such deliverable.
    #[cfg_attr(not(feature = "occt"), allow(dead_code))]
    pub fn settled(&self, index: usize) -> Option<InsertionOrder> {
        let root = *self.roots.get(index)?;
        let d = Deliverable::new(self.design, root);
        let gate = self.gate_order(root, &d.graph).cloned();
        Some(gate.unwrap_or_else(|| self.order(index, || self.search(index, &d))))
    }

    /// The search of deliverable `index`, which is `d`, at its own pose.
    fn search(&self, index: usize, d: &Deliverable<'_>) -> InsertionOrder {
        let check = datum_core::mechanism::check_view(&d.design);
        crate::insertion_order_with(&check, &d.graph, &d.solved, &self.uncertified(index))
    }

    /// The gate's deliverables and the settled orders it solved, by deliverable.
    pub fn gate(
        &self,
    ) -> (
        &'a [datum_core::joint::JointScope],
        &'a [(usize, InsertionOrder)],
    ) {
        (&self.joints.scopes, self.gate)
    }

    /// The gate's settled order of the deliverable `root` over `graph`, when it solved one.
    pub fn gate_order(
        &self,
        root: Option<ShapeId>,
        graph: &datum_core::assembly::AssemblyGraph,
    ) -> Option<&'a InsertionOrder> {
        crate::spring_report::gate_order(&self.joints.scopes, self.gate, root, graph)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::insertion::{NoWay, OrderOutcome, Proof};

    /// Two poses of one machine, the second one held to a hair, so that its own stops are out of its reach.
    fn poses() -> (Design, Vec<Option<ShapeId>>) {
        let source = include_str!("../../datum-cli/tests/fixtures/spring_two_poses.datum")
            .replacen(
                "    } else {\n        slide(guide, bush, -2mm, 0mm, at);",
                "    } else {\n        slide(guide, bush, at, at + 0.001mm, at);",
                1,
            );
        let result = datum_core::pipeline::compile(&source);
        let roots = result.emits.iter().map(|e| e.shape).collect();
        (result.design.expect("a good design"), roots)
    }

    // Value: protects=a machine of several poses has no order only where each pose has a proof; fails_when=the proof of the
    // pose that is asked about counts for one in which only no way was found, or nobody has searched; why_new=#517;
    // seam=the orders are written by hand; no_claim=the searches.
    #[test]
    fn several_poses_have_no_order_only_with_a_proof_each() {
        let (design, roots) = poses();
        let proof = || Proof::recorded("never-apart", "p".into()).expect("a reason of a proof");
        let proven = || InsertionOrder {
            outcome: OrderOutcome::Blocked(proof()),
            ..InsertionOrder::default()
        };
        let not_found = InsertionOrder {
            outcome: OrderOutcome::Indeterminate,
            no_way: Some(NoWay::default()),
            ..InsertionOrder::default()
        };
        let settled = |there: Option<InsertionOrder>| {
            let of = |k: usize| {
                assert_eq!(k, 0, "the pose that the second one is reached from");
                there.clone()
            };
            settle(&design, &roots, 1, proven(), &[], of)
        };
        assert!(settled(Some(proven())).has_no_order());
        for there in [Some(not_found), None] {
            let order = settled(there);
            assert!(
                order.is_indeterminate() && order.no_way.is_some(),
                "{order:?}"
            );
        }
        assert!(settled(Some(InsertionOrder::default())).is_ordered());
    }

    #[test]
    fn a_stated_order_cannot_borrow_another_poses_order() {
        let (mut design, roots) = poses();
        let root = roots[1].expect("pressed pose");
        design.stated_orders.push(datum_core::ir::StatedOrder {
            root,
            members: vec![],
        });
        let blocked = InsertionOrder {
            outcome: OrderOutcome::StatedBlocked,
            ..Default::default()
        };
        let order = settle(&design, &roots, 1, blocked, &[], |_| {
            Some(InsertionOrder::default())
        });
        assert_eq!(order.outcome, OrderOutcome::StatedBlocked);
    }

    #[test]
    fn only_the_same_spring_steps_can_use_a_resting_emit() {
        let source = include_str!("../../datum-cli/tests/fixtures/twin_lid.datum")
            .replace("fn main() {\n    process fdm;", "fn pack(at: Length) -> Part {")
            .replace("-2mm, 0mm, 0mm);", "-2mm, 0mm, at);")
            .replace("spring(provide(base", "let left = spring(provide(base")
            .replace("spring(provide(stand", "let right = spring(provide(stand")
            .replace("emit assembly(base, stand, lid, keeper1, keeper2, clamp);",
                "return assembly(base,steps:[stand,right,left,lid,keeper1,keeper2,clamp]);")
            + "fn main(){process fdm; let resting=pack(0mm); let pressed=pack(-1mm); emit resting; emit pressed;}";
        let r = datum_core::pipeline::compile(&source);
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let mut d = r.design.expect("design");
        let roots: Vec<_> = r.emits.iter().map(|e| e.shape).collect();
        let settled = |d: &Design| {
            settle(
                d,
                &roots,
                1,
                InsertionOrder {
                    outcome: OrderOutcome::Indeterminate,
                    ..Default::default()
                },
                &[],
                |_| Some(InsertionOrder::default()),
            )
        };
        assert_eq!(settled(&d).mounting_pose.and_then(|p| p.emitted), Some(1));
        d.stated_orders[1].members[2].springs.reverse();
        assert!(settled(&d).is_indeterminate());
    }
}
