//! What stands beside the springs of an assembly besides its members: the hardware, and all that a printed screw turns past a
//! spring, at every angle. The check of the finished pose and the motion of the springs read the same list.

use crate::assembly::{AssemblyGraph, SolveResult};
use crate::fitted::room::placed_with_nuts;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::Design;
use crate::mechanism::check_view;
use crate::mechanism::turning::{Standing, Turns};
use crate::span::Span;
use crate::spring::SpringSiteId;
use crate::spring_pose::PoseSet;
use std::collections::BTreeMap;

#[derive(Clone)]
pub(crate) struct Beside {
    pub name: String,
    pub span: Span,
    /// The member that it moves with.
    pub owner: Option<usize>,
    /// It in its place, or why there is none.
    pub solid: Result<Handle, String>,
    /// That is only what it is within, somewhere: what meets it may miss the piece.
    pub is_room: bool,
    /// The springs that it is there for (`None`: all), and in whose place it is there for them: that of a member, or behind these
    /// that of a piece of this list.
    pub springs: Option<(Vec<SpringSiteId>, usize)>,
}

impl Beside {
    pub(crate) fn is_for(&self, site: SpringSiteId) -> bool {
        (self.springs.as_ref()).is_none_or(|(all, _)| all.contains(&site))
    }

    /// Whether one of `all` is there for this spring in the place of that member or piece.
    pub(crate) fn has_another(all: &[Beside], site: SpringSiteId, place: usize) -> bool {
        let is_it = |h: &Beside| h.springs.as_ref().is_some_and(|(_, own)| *own == place);
        all.iter().any(|h| is_it(h) && h.is_for(site))
    }
}

/// Beside these springs, where the finished `members` stand. `in_motion`: each piece moves with its member, so a spring that a
/// printed screw turns past it is there as it is drawn.
pub(crate) fn beside(
    design: &Design,
    (graph, solved): (&AssemblyGraph, &SolveResult),
    members: &[Option<Handle>],
    (poses, in_motion): (&PoseSet, bool),
    backend: &mut impl GeometryBackend,
) -> Vec<Beside> {
    let hardware = placed_with_nuts(design, (graph, solved), members, backend);
    let mut all: Vec<Beside> = (hardware.iter())
        .map(|h| Beside {
            name: h.fitted.name.clone(),
            span: h.fitted.span,
            owner: h.owner(),
            solid: h.solid.clone(),
            is_room: h.is_room,
            springs: None,
        })
        .collect();
    if design.screws.is_empty() {
        return all;
    }
    // (The trace of what a thread takes up is made for the check view.)
    let view = check_view(design);
    let mut standing = Standing::of_members(Turns::of(&view, graph, solved), graph, members);
    let at = (&view, graph, solved);
    let elements = poses.elements.iter().map(|p| (p.site, p.members));
    let general = poses.general.iter().map(|p| (p.site, p.members));
    let names = crate::assembly::member_display_names(design, graph);
    // By the body, a member or a piece of hardware, and its turns past a spring.
    let mut turned: BTreeMap<(usize, Vec<usize>), Vec<SpringSiteId>> = BTreeMap::new();
    for (site, spring) in elements.chain(general) {
        let on = [spring.a, spring.b];
        let own = (0..members.len()).filter(|m| !on.contains(m) && spring.guide != Some(*m));
        let own = own.map(|m| (m, [m; 2]));
        let hardware = hardware.iter().map(|h| h.fitted.joins);
        let hardware = hardware.enumerate().map(|(k, on)| (members.len() + k, on));
        for (body, fixed_to) in own.chain(hardware) {
            let turns = &standing.turns;
            let rounds = match in_motion {
                true => turns.rounds(fixed_to, &turns.shared(fixed_to, on)),
                false => turns.onto(fixed_to, on),
            };
            if !rounds.is_empty() {
                turned.entry((body, rounds)).or_default().push(site);
            }
        }
    }
    for ((body, rounds), springs) in turned {
        let (mut one, solid) = match body.checked_sub(members.len()) {
            None => {
                let Some(placed) = members[body] else {
                    continue;
                };
                let solid = standing.turned(at, (body, placed), &rounds, backend);
                let shape = design.shapes.get(graph.parts[body].shape.0);
                let one = Beside {
                    name: names[body].clone(),
                    span: shape.map_or(Span::new(0, 0), |s| s.span),
                    owner: Some(body),
                    solid: Err(String::new()),
                    is_room: false,
                    springs: None,
                };
                (one, solid)
            }
            Some(k) => {
                let one = all[k].clone();
                let mut round = |solid| standing.piece(&rounds, solid, backend);
                let solid = one.solid.clone();
                let solid = solid.and_then(|solid| round(solid).map_err(|e| e.message));
                (one, solid)
            }
        };
        one.name = format!("{} (at some angle of its printed screw)", one.name);
        one.solid = solid.and_then(|solid| solid.ok_or_else(|| "it could not be turned".into()));
        one.springs = Some((springs, body));
        all.push(one);
    }
    all
}
