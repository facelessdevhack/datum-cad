//! What is not mounted (`reference(…)`), in the steps that fix something to it.
//!
//! Nothing says when it is put there. So it is there from the first step whose words fix something
//! to it, on the part it hangs on, wherever that stands by then, and goes where that goes from then
//! on. What no step names is in none.

use std::collections::{BTreeMap, BTreeSet};

use super::super::moves::{Come, Item, Step};
use super::threading::put_on_first;
use super::Writer;
use crate::insertion::threading::carrier;
use crate::ir::ConnectorKind;

impl Writer<'_> {
    /// Those of `members` that are not mounted.
    pub(super) fn not_mounted(&self, members: &[usize]) -> Vec<Come> {
        let env = |m: usize| self.is_reference(m);
        let members: BTreeSet<usize> = members.iter().copied().filter(|&m| env(m)).collect();
        let on = |m| carrier(self.design, self.graph, &env, &|k| self.place(k), m);
        let come = |m| Come::onto(Item::Member(m), on(m));
        members.into_iter().map(come).collect()
    }

    /// Say in the `step` that brings `m` in what was on that when its way in was checked, unless the
    /// words of a threading do.
    pub(super) fn with_what_is_on(&self, m: usize, step: &mut Step) {
        let base = self.group(m).and_then(|g| self.order.subassemblies.get(g));
        let base = base.and_then(|sub| sub.members.first().copied());
        let threaded = [Some(m), base].into_iter().flatten();
        let threadings = threaded.filter_map(|m| self.order.threadings.get(&m));
        let mut on = self.motions.on[m].clone();
        on.retain(|&k| self.is_reference(k));
        threadings.for_each(|th| on.retain(|k| !th.with.contains(k)));
        let shown = |k: usize| format!("`{}`", self.name(k));
        let ways = match self.place(m) {
            Some(0) => "Every way in",
            _ => "The way in",
        };
        step.text.push_str(&put_on_first(ways, &on, &shown));
        step.references.extend(self.not_mounted(&on));
    }

    /// The part that brings `m` into the machine: `m` itself, or what it goes along with where it is not
    /// mounted.
    pub(super) fn brought_by(&self, m: usize) -> usize {
        if !self.is_reference(m) {
            return m;
        }
        let env = |k: usize| self.is_reference(k);
        carrier(self.design, self.graph, &env, &|k| self.place(k), m).unwrap_or(m)
    }

    /// Whether a step says the joint of connector `c` to `other`, which is not mounted. An `attach` is no
    /// step (it only says where a bought part is), and the place that the machine stands in is not there
    /// when it is put together.
    pub(super) fn says_joint_to(&self, c: usize, other: usize) -> bool {
        let part = self.graph.parts.get(other);
        let joins = self.kind(c).is_some_and(|k| k != ConnectorKind::Attach);
        joins && part.is_some_and(|p| !self.design.is_place(p.shape))
    }

    /// The joints of what `m` brings with it to parts that were placed before place `at`, of the same
    /// `group`: `(connector, part, what is brought)`. (A joint that holds the part to the bought one makes
    /// that one come with the part or earlier; one like a `pivot` does not.)
    pub(super) fn joins_brought(
        &self,
        at: usize,
        m: usize,
        group: Option<usize>,
    ) -> Vec<(usize, usize, usize)> {
        let brought = (0..self.graph.parts.len()).filter(|&r| r != m && self.brought_by(r) == m);
        let joins = brought.flat_map(|r| self.joins(r).map(move |(c, x)| (c, x, r)));
        let said = |&(c, x, r): &(usize, usize, usize)| {
            let earlier = self.place(x).is_some_and(|p| p < at);
            let here = group.is_none() || self.group(x) == group;
            earlier && here && self.says_joint_to(c, r) && self.fastened(c).is_none()
        };
        joins.filter(said).collect()
    }

    pub(super) fn is_reference(&self, m: usize) -> bool {
        let part = self.graph.parts.get(m);
        self.place(m).is_none() && part.is_some_and(|p| self.design.is_environment(p.shape))
    }
}

/// Every reference comes with the first of the `steps` that names it, or the one that brings what it
/// is on where that is later, and goes along from then on.
pub(super) fn go_along(steps: &mut [Step]) {
    let mut there: BTreeSet<Item> = BTreeSet::new();
    let mut named: BTreeSet<Item> = BTreeSet::new();
    let mut waiting: Vec<Come> = Vec::new();
    let mut on: BTreeMap<Item, Vec<Item>> = BTreeMap::new();
    for step in steps {
        there.extend(step.brings.iter().map(|c| c.item));
        waiting.append(&mut step.references);
        let ready = |r: &Come| r.onto.is_none_or(|o| there.contains(&o));
        let (come, wait) = std::mem::take(&mut waiting).into_iter().partition(ready);
        (step.references, waiting) = (come, wait);
        step.references.retain(|r| named.insert(r.item));
        for r in &step.references {
            on.entry(r.onto.unwrap_or(r.item)).or_default().push(r.item);
        }
        for moves in &mut step.stages {
            // (A bought pinion turns by itself.)
            let moved: BTreeSet<Item> = moves.iter().flat_map(|m| &m.items).copied().collect();
            for m in moves.iter_mut().filter(|m| !m.way.is_empty()) {
                let along = m.items.iter().filter_map(|x| on.get(x)).flatten();
                let along: Vec<Item> = along.filter(|r| !moved.contains(r)).copied().collect();
                m.items.extend(along);
            }
        }
    }
}
