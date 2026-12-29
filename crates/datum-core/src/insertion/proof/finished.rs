//! What a proof may read: what holds of the finished machine in every order, whatever was put together before the
//! rest. Nothing of it comes from a state of a search: not what is in, not what goes along with what, and not which
//! bolts are still put in.
//!
//! - The bodies stand where the collision check judges them ([`as_judged`]): every joint at its value, every spring
//!   installed.
//! - A printed leaf bends, so it is in nobody's way. Its part is there without it, where its pose is known.
//! - A part turned in a printed thread stands at some angle. What it has at each of them is there ([`turn_core`]).
//! - Of a bought body nobody knows whether it bends, opens or comes in pieces, nor what it came fastened to
//!   ([`is_put_in`]). It is where it is drawn in the end, but nothing is shown by it on the way there.

use super::{in_words, Collision, Solid, Why};
use crate::assembly::{member_display_names, AssemblyGraph, SolveResult};
use crate::assembly_collision::member_box;
use crate::assembly_collision::{as_judged, colliding_as_judged};
use crate::geom::{placement_of, GeometryBackend, Handle, Placements};
use crate::ir::{ConnectorKind, Design};
use crate::mechanism::turning::{On, Standing};
use crate::spring::printed::leaves_in;
use crate::spring_pose::general::Body;
use std::collections::BTreeMap;

pub(super) struct Finished<'a> {
    pub(super) design: &'a Design,
    pub(super) graph: &'a AssemblyGraph,
    pub(super) solved: SolveResult,
    /// The members as the collision check judges them.
    pub(super) judged: Placements,
    /// How they stand to each other, as all that they take up and as what is there of them in every finished machine.
    pub(super) standing: Standing,
    pub(super) least: Standing,
    /// Whether nobody knows where one of a member's leaves is.
    adrift: Vec<bool>,
}

/// Whether member `m` is not made for this machine: bought, or of the place it stands in.
pub(super) fn is_bought(design: &Design, graph: &AssemblyGraph, m: usize) -> bool {
    let shape = graph.parts[m].shape;
    design.is_environment(shape) || design.is_reference(shape)
}

/// Whether member `m` has a printed leaf.
pub(super) fn has_a_leaf(design: &Design, graph: &AssemblyGraph, m: usize) -> bool {
    !design.printed_leaves.is_empty() && leaves_in(design, graph.parts[m].shape) > 0
}

/// Whether member `m` is made for this machine and has no leaf: whenever it is there, it is there as it is drawn.
pub(super) fn is_stiff(design: &Design, graph: &AssemblyGraph, m: usize) -> bool {
    !is_bought(design, graph, m) && !has_a_leaf(design, graph, m)
}

/// Whether the two `members`, or a bolt between them, are put together when this machine is built, whatever comes ready
/// made: two bought bodies may have come as one, and the place the machine stands in is there.
pub(super) fn is_put_in(design: &Design, graph: &AssemblyGraph, members: [usize; 2]) -> bool {
    let [a, b] = members.map(|m| design.is_place(graph.parts[m].shape));
    a != b || members.iter().any(|&m| !is_bought(design, graph, m))
}

impl<'a> Finished<'a> {
    /// `placements`: the members as they were lowered, and how they stand to each other.
    pub(super) fn of(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        (placements, standing): (&Placements, &Standing),
        backend: &mut impl GeometryBackend,
    ) -> Self {
        let solved = crate::assembly::solve(design, graph);
        let (judged, standing) = as_judged(design, graph, (placements, standing), backend);
        let n = graph.parts.len();
        let mut adrift = vec![false; n];
        if !design.printed_leaves.is_empty() {
            let poses = crate::spring_pose::resolve_poses(design, graph, &solved).general;
            for (m, part) in graph.parts.iter().enumerate() {
                let leaves = leaves_in(design, part.shape);
                let posed = poses.iter().filter(|p| p.members.a == m);
                let posed = posed.filter(|p| matches!(p.body, Body::Leaf(_))).count();
                let bent =
                    placement_of(&judged, part.shape) != placement_of(placements, part.shape);
                adrift[m] = leaves > 0 && !(bent && leaves == posed);
            }
        }
        let least = standing.at_every_angle((design, graph, &solved), &judged, backend);
        Finished {
            design,
            graph,
            solved,
            judged,
            least,
            standing,
            adrift,
        }
    }

    pub(super) fn solids(&self) -> Vec<Option<Handle>> {
        let parts = self.graph.parts.iter();
        parts.map(|p| placement_of(&self.judged, p.shape)).collect()
    }

    /// What of member `m` is there in every finished machine for what is fixed to both `to`. `None`: nothing, or that is not
    /// known.
    pub(super) fn there(&self, m: usize, to: On) -> Option<Handle> {
        let placed = placement_of(&self.judged, self.graph.parts[m].shape);
        (self.least.solid(m, to, placed)).filter(|_| !self.adrift[m])
    }

    /// The `solids` of a piece of hardware `on` these two as far as they are there in every finished machine for member `m`, each
    /// with its box. `seen`: those for other members, by the turns between.
    pub(super) fn pieces(
        &self,
        on: On,
        m: usize,
        solids: &[Solid],
        seen: &mut BTreeMap<Vec<usize>, Vec<Option<Solid>>>,
        backend: &mut impl GeometryBackend,
    ) -> Vec<Option<Solid>> {
        let turns = &self.least.turns;
        let rounds = turns.rounds(on, &turns.shared(on, [m; 2]));
        if rounds.is_empty() {
            return solids.iter().copied().map(Some).collect();
        }
        let each = seen.entry(rounds.clone()).or_insert_with(|| {
            let each = solids.iter().map(|(solid, _)| {
                let kept = self.least.piece(&rounds, *solid, backend).ok()??;
                Some((kept, member_box(backend, kept)))
            });
            each.collect()
        });
        each.clone()
    }

    /// Of each member, whether it is made for this machine as one rigid body, and stands in the view as it is made.
    pub(super) fn rigid(&self) -> Vec<bool> {
        let (design, graph) = (self.design, self.graph);
        let mut rigid: Vec<bool> = (0..graph.parts.len())
            .map(|m| is_stiff(design, graph, m))
            .collect();
        for e in &graph.edges {
            let kind = design.connectors.get(e.connector).map(|c| c.kind);
            let bends = kind.is_none_or(|k| {
                // (A screwed part stands in the view as all it sweeps in a turn.)
                matches!(
                    k,
                    ConnectorKind::Ball { .. }
                        | ConnectorKind::Hinge { .. }
                        | ConnectorKind::Peg { .. }
                        | ConnectorKind::Lock { .. }
                        | ConnectorKind::Ride { .. }
                        | ConnectorKind::Flexure { .. }
                        | ConnectorKind::Bayonet { .. }
                        | ConnectorKind::Screw { .. }
                )
            });
            if bends {
                (rigid[e.a], rigid[e.b]) = (false, false);
            }
        }
        for (m, part) in graph.parts.iter().enumerate() {
            rigid[m] &= !super::has_a_thread(design, part.shape);
        }
        rigid
    }

    /// Those of the `pairs`, which the collision check tells of, that collide in every finished machine.
    pub(super) fn always_collide(
        &self,
        pairs: &[(usize, usize)],
        backend: &mut impl GeometryBackend,
    ) -> Vec<(usize, usize)> {
        let is_known = |&&(a, b): &&(usize, usize)| {
            let put_together = is_put_in(self.design, self.graph, [a, b]);
            put_together && !self.adrift[a] && !self.adrift[b]
        };
        let known: Vec<(usize, usize)> = pairs.iter().filter(is_known).copied().collect();
        let turns = &self.least.turns;
        let is_turned = |&&(a, b): &&(usize, usize)| turns.are_apart([a; 2], [b; 2]);
        let mut asked = vec![false; self.graph.parts.len()];
        for &(a, b) in known.iter().filter(is_turned) {
            (asked[a], asked[b]) = (true, true);
        }
        if !asked.contains(&true) {
            return known;
        }
        let stood = (&self.judged, &self.least);
        let still = colliding_as_judged(self.design, self.graph, stood, &asked, backend);
        let still: Vec<_> = still.iter().map(|p| (p.a, p.b)).collect();
        let stays = |p: &(usize, usize)| !is_turned(&p) || still.contains(p);
        known.into_iter().filter(stays).collect()
    }

    /// That the `pairs` collide, which the collision check tells of.
    pub(super) fn collision(
        &self,
        pairs: &[(usize, usize)],
        backend: &mut impl GeometryBackend,
    ) -> Option<Collision> {
        let names = member_display_names(self.design, self.graph);
        let always = self.always_collide(pairs, backend);
        match in_words(&names, &always) {
            Some(said) => Some(Collision::Always(Why::Overlap { said }.into())),
            None => in_words(&names, pairs).map(Collision::Seen),
        }
    }
}
