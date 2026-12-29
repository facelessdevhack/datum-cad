//! Which parts run into each other where they stand.
//!
//! A way into a place ends in it. Where the collision check says that two parts collide there, no way
//! ends there for the one that goes in last, so none with turns or bends is looked for. It is that
//! check's own verdict ([`colliding_pairs`]).

use super::LocatedGeom;
use crate::assembly::{member_display_names, member_in_words};
use crate::assembly_collision::colliding_pairs;
use crate::geom::GeometryBackend;
use std::collections::BTreeSet;
use std::sync::{Arc, Mutex};

/// So many pairs are named at most.
const NAMED: usize = 3;

/// What was asked so far of the members where they stand.
#[derive(Clone, Default)]
pub(super) struct Overlaps(Arc<Mutex<Asked>>);

#[derive(Default)]
struct Asked {
    /// Every two of the members of one of these states were judged.
    states: Vec<Vec<bool>>,
    /// Those that collide, the lower number first.
    collide: BTreeSet<(usize, usize)>,
}

impl LocatedGeom<'_> {
    /// The pairs of members of the state `present` that collide where they stand.
    pub(super) fn colliding(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> Vec<(usize, usize)> {
        let there = &present[..self.graph.parts.len()];
        let Ok(mut asked) = self.overlaps.0.lock() else {
            return Vec::new();
        };
        let within = |state: &Vec<bool>| there.iter().zip(state).all(|(&x, &known)| known || !x);
        if !asked.states.iter().any(within) {
            let mark = backend.arena_mark();
            let found = colliding_pairs(self.design, self.graph, &self.seated, there, backend);
            if backend.arena_truncate(mark).is_err() {
                return Vec::new();
            }
            asked.collide.extend(found.iter().map(|p| (p.a, p.b)));
            asked.states.push(there.to_vec());
        }
        let both = |&&(a, b): &&(usize, usize)| there[a] && there[b];
        asked.collide.iter().filter(both).copied().collect()
    }

    /// Whether one of `parts`, or of what goes along with it, is in one of the `pairs` with anything else.
    pub(super) fn ends_in_another(&self, pairs: &[(usize, usize)], parts: &[usize]) -> bool {
        parts.iter().any(|&m| {
            let own = |x: usize| x == m || self.aboard.on(m).contains(&x);
            pairs.iter().any(|&(a, b)| own(a) != own(b))
        })
    }

    /// [`who_collides`] of these members.
    pub(super) fn who_collides(&self, pairs: &[(usize, usize)], stuck: &[usize]) -> Option<String> {
        who_collides(&member_display_names(self.design, self.graph), pairs, stuck)
    }
}

/// Which of the `pairs` have one of the `stuck` parts, in words. `None`: none has.
pub(super) fn who_collides(
    names: &[String],
    pairs: &[(usize, usize)],
    stuck: &[usize],
) -> Option<String> {
    let of_these = |(a, b): &&(usize, usize)| stuck.contains(a) || stuck.contains(b);
    let pairs: Vec<_> = pairs.iter().filter(of_these).collect();
    let mut named: Vec<String> = (pairs.iter().take(NAMED))
        .map(|(a, b)| {
            let [a, b] = [a, b].map(|&m| member_in_words(names, m));
            format!("{a} and {b}")
        })
        .collect();
    match pairs.len().saturating_sub(NAMED) {
        0 => {}
        1 => named.push("one more pair".to_string()),
        more => named.push(format!("{more} more pairs")),
    }
    (!pairs.is_empty()).then(|| collide(&named.join(", ")))
}

/// That `they` are in each other where they stand.
pub(super) fn collide(they: &str) -> String {
    format!("{they} collide where they stand in the finished assembly")
}
