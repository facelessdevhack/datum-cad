//! What turns with a printed screw. Nobody knows at which angle one ends, and what is fixed to it ends at the same one:
//! the part with the thread and all that is fixed to it are one TURNING UNIT. Two bodies of a unit stand to each other as
//! they are drawn; to every other body each of them is somewhere in its turn about the axis of the thread.

use super::{build_bands, build_turn_core, screwed_members, turn_envelope_bands};
use super::{Transform, UntracedTurn};
use crate::assembly::{
    interface_member_frame, world_interface_frame, AssemblyEdge, AssemblyGraph, SolveResult,
};
use crate::geom::{placement_of, GeometryBackend, GeometryResult, Handle, Placements};
use crate::ir::{ConnectorKind, Design, ShapeId};
use std::collections::{BTreeMap, BTreeSet};

mod envelope;
pub(super) use envelope::kept_bands;
use envelope::{kept, swept};

/// How far (mm) from the axis of a thread a joint may lie and still turn about it.
const ON_AXIS_MM: f64 = 1e-4;

/// What a body goes with: a member (twice), or the two members that a piece of hardware or a spring is fixed to.
pub type On = [usize; 2];

/// One part that a `screw` turns, and what goes round with it.
#[derive(Clone, Debug, PartialEq)]
pub struct Turn {
    /// The part, the interface with its thread and the `screw` (index into [`Design::connectors`]).
    pub member: usize,
    pub iface: usize,
    pub connector: usize,
    /// The frame of the thread in the world: the axis is its `+Z`.
    pub axis: Option<Transform>,
    /// The members that stand at every angle: the part, and what is fixed to it.
    pub round: Vec<bool>,
    /// Those that stand to each of these as they are drawn: also what hangs on them by a joint beside the axis.
    pub along: Vec<bool>,
    /// Those that look the same at every angle: round about the axis by the way they are made.
    same: Vec<bool>,
    /// The machine holds the part at a second place, so what is fixed to it does not turn. It is taken at every angle itself,
    /// for all others.
    pub held: bool,
}

/// All of a deliverable, in the order of its connectors.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Turns {
    pub all: Vec<Turn>,
    /// Of each member, the turns that it goes along with.
    with: Vec<Vec<usize>>,
}

/// The members that `from` is joined to over the edges that `count`, without going into those `not`.
fn joined(
    graph: &AssemblyGraph,
    from: usize,
    not: &[bool],
    count: &dyn Fn(&AssemblyEdge) -> bool,
) -> Vec<bool> {
    let mut joined = vec![false; graph.parts.len()];
    let mut stack = vec![from];
    while let Some(m) = stack.pop() {
        if not[m] || std::mem::replace(&mut joined[m], true) {
            continue;
        }
        let edges = graph.edges.iter().filter(|e| e.a == m || e.b == m);
        stack.extend(edges.filter(|e| count(e)).map(|e| e.a + e.b - m));
    }
    joined
}

/// Whether the direction `d` of the frame `to`, seen from an axis, is along that, and its origin on it.
fn is_on_axis(to: &Transform, d: [f64; 3]) -> bool {
    to.trans[0].hypot(to.trans[1]) <= ON_AXIS_MM && to.apply_dir(d)[2].abs() >= 1.0 - 1e-9
}

/// Whether a joint of this kind with its frame at `at` lets one side of it turn about the `axis` while the other stands.
fn lets_turn(kind: ConnectorKind, at: &Transform, axis: &Transform) -> bool {
    use ConnectorKind as K;
    let to_axis = axis.inverse().compose(at);
    let up = [0.0, 0.0, 1.0];
    match kind {
        // (A nut or a bolt on the axis clamps at any angle.)
        K::PanelMount | K::Bolted { .. } | K::BoltedWithWasher { .. } => is_on_axis(&to_axis, up),
        K::Screw { .. } | K::Pivot { .. } | K::Slide { .. } | K::Coaxial => {
            is_on_axis(&to_axis, up)
        }
        K::Hinge { .. } => is_on_axis(&to_axis, [1.0, 0.0, 0.0]),
        K::Ball { .. } => to_axis.trans[0].hypot(to_axis.trans[1]) <= ON_AXIS_MM,
        K::Rest { .. } | K::FaceMate => to_axis.apply_dir(up)[2].abs() >= 1.0 - 1e-9,
        _ => false,
    }
}

impl Turns {
    pub fn of(design: &Design, graph: &AssemblyGraph, solved: &SolveResult) -> Turns {
        if design.screws.is_empty() {
            return Turns::default();
        }
        let turned = screwed_members(design, graph).into_iter();
        let turned = turned.filter(|t| t.0 < graph.parts.len());
        let all: Vec<Turn> = turned
            .map(|t| Turn::of(design, (graph, solved), t))
            .collect();
        let with = |m: usize| (0..all.len()).filter(|&k| all[k].along[m]).collect();
        let with = (0..graph.parts.len()).map(with).collect();
        Turns { all, with }
    }

    /// The turns that what is fixed to both `on` goes along with.
    fn with(&self, on: On) -> Vec<usize> {
        let [a, b] = on.map(|m| self.with.get(m).map_or(&[][..], |w| w));
        a.iter().copied().filter(|k| b.contains(k)).collect()
    }

    /// THE QUESTION that every reader asks of two bodies: which positions to each other can they have? This is the half of
    /// the answer that is the same for both: the turns that both go along with. As far as these go they stand to each other
    /// as they are drawn; the rest are the [`Self::rounds`] of each beside the shared ones, at any angle of each.
    pub fn shared(&self, a: On, b: On) -> Vec<usize> {
        let b = self.with(b);
        let mut both = self.with(a);
        both.retain(|k| b.contains(k));
        both
    }

    /// The other half: the turns beside the `shared` ones that take what is fixed to both `on` round, the inner one first; of
    /// those about one axis the first, and none about which the body is the same at every angle. Of several threads of its own
    /// one counts: the last, but one that is free to turn before one that is not.
    pub fn rounds(&self, on: On, shared: &[usize]) -> Vec<usize> {
        let is_apart = |k: &usize| {
            let round = &self.all[*k].round;
            !shared.contains(k) && round[on[0]] && round[on[1]]
        };
        let mut all: Vec<usize> = self.with(on).into_iter().filter(is_apart).collect();
        let is_own = |k: usize| on == [self.all[k].member; 2];
        let own = all.iter().copied().filter(|&k| is_own(k));
        let own = own.max_by_key(|&k| (!self.all[k].held, k));
        all.retain(|&k| !is_own(k) || Some(k) == own);
        all.sort_by_key(|&k| self.all[k].along.iter().filter(|a| **a).count());
        self.really(on, all)
    }

    /// Those of the turns `one` after the other that move what is fixed to both `on`.
    fn really(&self, on: On, mut one: Vec<usize>) -> Vec<usize> {
        one.dedup_by(|b, a| {
            let both = self.all[*a].axis.zip(self.all[*b].axis);
            both.is_some_and(|(a, b)| is_on_axis(&a.inverse().compose(&b), [0.0, 0.0, 1.0]))
        });
        let is_same = |k: &&usize| on[0] == on[1] && self.all[**k].same[on[0]];
        let still = one.iter().take_while(is_same).count();
        one.split_off(still)
    }

    /// All positions of what is fixed to both `on` to what is fixed to both `of`, brought onto the first: the turns that take it
    /// round while the other one stays as it is drawn.
    pub(crate) fn onto(&self, on: On, of: On) -> Vec<usize> {
        let shared = self.shared(on, of);
        let mut all = self.rounds(on, &shared);
        all.extend(self.rounds(of, &shared).into_iter().rev());
        self.really(on, all)
    }

    /// Whether the two may stand to each other in another way than they are drawn.
    pub fn are_apart(&self, a: On, b: On) -> bool {
        let shared = self.shared(a, b);
        [a, b]
            .iter()
            .any(|&on| !self.rounds(on, &shared).is_empty())
    }

    /// Whether a printed screw takes member `m` round.
    pub fn is_round(&self, m: usize) -> bool {
        self.all.iter().any(|t| t.round[m])
    }

    /// Whether what is fixed to both `on` goes along with all of the `shared` turns.
    pub(crate) fn goes_along(&self, on: On, shared: &[usize]) -> bool {
        on.iter()
            .all(|&m| shared.iter().all(|&k| self.all[k].along[m]))
    }

    /// All that two of the bodies can share, nothing first.
    pub(crate) fn scopes(&self) -> Vec<Vec<usize>> {
        let each: BTreeSet<&Vec<usize>> = self.with.iter().collect();
        let mut scopes = BTreeSet::from([Vec::new()]);
        for a in &each {
            for b in &each {
                scopes.insert(a.iter().copied().filter(|k| b.contains(k)).collect());
            }
        }
        let mut scopes: Vec<Vec<usize>> = scopes.into_iter().collect();
        // (A part that nothing turns with shares its turn with nobody.)
        scopes.retain(|s| {
            let mut sharing = (0..self.with.len()).filter(|&m| self.goes_along([m; 2], s));
            s.is_empty() || sharing.nth(1).is_some()
        });
        scopes
    }
}

impl Turn {
    fn of(
        design: &Design,
        (graph, solved): (&AssemblyGraph, &SolveResult),
        (member, iface, connector): (usize, usize, usize),
    ) -> Turn {
        let n = graph.parts.len();
        let axis = world_interface_frame(design, graph, solved, iface, member);
        let kind = |e: &AssemblyEdge| design.connectors.get(e.connector).map(|c| c.kind);
        // (Wheels that mesh hold no one's turn: the other one turns, too.)
        let joins =
            |e: &AssemblyEdge| e.connector != connector && kind(e) != Some(ConnectorKind::GearMesh);
        let turns: Vec<usize> = (graph.edges.iter().filter(|e| joins(e)))
            .filter(|e| {
                let c = &design.connectors[e.connector];
                let at = world_interface_frame(design, graph, solved, c.a, e.a);
                at.zip(axis)
                    .is_some_and(|(at, axis)| lets_turn(c.kind, &at, &axis))
            })
            .map(|e| e.connector)
            .collect();
        // (What lets a body turn about the axis holds it nowhere, whichever body of the unit it is on.)
        let holds = |e: &AssemblyEdge| joins(e) && !turns.contains(&e.connector);
        let stands = |among: &[bool]| {
            let own = graph.edges.iter().find(|e| e.connector == connector);
            let other = own.map(|e| e.a + e.b - member);
            let is_place = |m: usize| design.is_place(graph.parts[m].shape);
            (0..n).any(|m| among[m] && (m == 0 || Some(m) == other || is_place(m)))
        };
        let is_fixed = |e: &AssemblyEdge| joins(e) && kind(e).is_some_and(stays_on);
        let mut along = joined(graph, member, &vec![false; n], &holds);
        let held = axis.is_none() || stands(&along);
        // What is fixed over a thread or a clamp on the same axis goes along where nothing else holds it. (What turns there or
        // lies there stays while the screw turns.)
        let across = |along: &[bool]| {
            let mut across = (graph.edges.iter()).filter(|e| {
                turns.contains(&e.connector) && is_fixed(e) && along[e.a] != along[e.b]
            });
            across.find_map(|e| {
                let to = if along[e.a] { e.b } else { e.a };
                Some(joined(graph, to, along, &holds)).filter(|beyond| !stands(beyond))
            })
        };
        while let Some(beyond) = across(&along).filter(|_| !held) {
            (along.iter_mut().zip(beyond)).for_each(|(a, b)| *a |= b);
        }
        let (round, along) = if held {
            let alone: Vec<bool> = (0..n).map(|m| m == member).collect();
            (alone.clone(), alone)
        } else {
            let out: Vec<bool> = along.iter().map(|a| !a).collect();
            (joined(graph, member, &out, &is_fixed), along)
        };
        let looks_the_same = |m: usize| {
            let line = solved.placement(m)?.inverse().compose(&axis?);
            let line = (line.trans, line.apply_dir([0.0, 0.0, 1.0]));
            let shape = graph.parts[m].shape;
            Some(crate::retention::round_by_construction(
                design, graph, shape, line,
            ))
        };
        // (Nobody else is asked where the part is alone. Its thread is not round: that is what its own bands are for.)
        let is_asked = |m: usize| m != member && along.iter().filter(|a| **a).count() > 1;
        let same = (0..n).map(|m| is_asked(m) && looks_the_same(m) == Some(true));
        Turn {
            member,
            iface,
            connector,
            axis,
            same: same.collect(),
            round,
            along,
            held,
        }
    }
}

/// Of a part that is no stop because of what turns it.
const NOWHERE: &str = "nothing of it is shown to be there at every angle";

/// The members of an assembly view with the turns of its printed screws. A body has more than one shape here: as it is
/// drawn for what turns with it, and for any other all that it takes up in a turn, or, among the `least` (the view for
/// retention, the proofs), what it has at every angle. What it is for those that share no turn with it is among the placements.
#[derive(Clone, Debug, Default)]
pub struct Standing {
    pub turns: Turns,
    shapes: Vec<ShapeId>,
    least: bool,
    /// The members of units of more than one, as they are drawn,
    drawn: BTreeMap<usize, Handle>,
    /// those that turn by themselves, as they are drawn (among the placements they are what they take up there),
    alone: BTreeMap<usize, Handle>,
    /// and each member that turns on these turns. `None`: nothing, or nobody knows.
    bodies: BTreeMap<(usize, Vec<usize>), Option<Handle>>,
    /// Of the `least`: what turns with another part and is nowhere at every angle.
    nowhere: Vec<UntracedTurn>,
}

/// The machine for one claim between two members.
pub(crate) struct Between {
    pub solids: Vec<Option<Handle>>,
    /// The parts that are there at their modeled angle only.
    pub at_their_angle: Vec<UntracedTurn>,
    /// Those of which not all is there at every angle.
    pub thinned: Vec<UntracedTurn>,
}

/// A design and its members where they stand.
pub(crate) type At<'a> = (&'a Design, &'a AssemblyGraph, &'a SolveResult);

impl Standing {
    /// Puts into the `placements` what each member that turns takes up there (of a retention view: what it has at every
    /// angle). Also those members of which that is not known: they stay as they are drawn (`W0771`).
    pub(super) fn build(
        design: &Design,
        backend: &mut impl GeometryBackend,
        placements: &mut Placements,
    ) -> (Standing, Vec<UntracedTurn>) {
        let graph = crate::assembly::build_graph(design);
        let solved = crate::assembly::solve(design, &graph);
        let placed: Vec<_> = (graph.parts.iter())
            .map(|p| placement_of(placements, p.shape))
            .collect();
        let turns = Turns::of(design, &graph, &solved);
        let mut standing = Standing {
            least: design.view_subset,
            ..Standing::of_members(turns, &graph, &placed)
        };
        let untraced = standing.fill((design, &graph, &solved), placements, backend);
        for ((m, rounds), body) in &standing.bodies {
            if let Some(body) = body.filter(|_| *rounds == standing.turns.rounds([*m; 2], &[])) {
                let shape = standing.shapes[*m];
                let slots = placements.iter_mut().filter(|(s, _)| *s == shape);
                slots.for_each(|slot| slot.1 = body);
            }
        }
        (standing, untraced)
    }

    /// For members that are `placed` as they are drawn. No body is there yet ([`Self::turned`]).
    pub(crate) fn of_members(
        turns: Turns,
        graph: &AssemblyGraph,
        placed: &[Option<Handle>],
    ) -> Standing {
        let is_with_others =
            |t: &Turn, m: usize| t.round[m] && t.along.iter().filter(|a| **a).count() > 1;
        let is_one = |m: &usize| turns.all.iter().any(|t| is_with_others(t, *m));
        let is_alone = |m: &usize| !is_one(m) && turns.all.iter().any(|t| t.member == *m);
        let placed = |m: usize| Some((m, placed[m]?));
        let all = 0..graph.parts.len();
        Standing {
            drawn: all.clone().filter(is_one).filter_map(placed).collect(),
            alone: all.filter(is_alone).filter_map(placed).collect(),
            shapes: graph.parts.iter().map(|p| p.shape).collect(),
            turns,
            ..Default::default()
        }
    }

    /// The bodies of all members for whatever they may stand to. Those of which that is not known.
    fn fill(
        &mut self,
        at: At,
        placements: &Placements,
        backend: &mut impl GeometryBackend,
    ) -> Vec<UntracedTurn> {
        let mut members: Vec<usize> = self.turns.all.iter().map(|t| t.member).collect();
        members.extend((0..self.shapes.len()).filter(|&m| self.turns.is_round(m)));
        let mut seen = BTreeSet::new();
        members.retain(|m| seen.insert(*m));
        let names = crate::assembly::member_display_names(at.0, at.1);
        let scopes = self.turns.scopes();
        let mut untraced = Vec::new();
        for m in members {
            let Some(placed) = placement_of(placements, self.shapes[m]) else {
                continue;
            };
            let is_own = self.turns.all.iter().any(|t| t.member == m);
            for scope in &scopes {
                let rounds = self.turns.rounds([m; 2], scope);
                if rounds.is_empty() || self.bodies.contains_key(&(m, rounds.clone())) {
                    continue;
                }
                let alone = is_own && rounds.len() == 1;
                let why = match self.turned(at, (m, placed), &rounds, backend) {
                    Ok(Some(_)) => continue,
                    Ok(None) if alone => "nothing of it is kept at every angle".into(),
                    Ok(None) => NOWHERE.to_string(),
                    Err(why) => why,
                };
                // (That nothing is left of what turns with another one is no fault: it stops nobody.)
                let list = match alone || !self.least {
                    true => &mut untraced,
                    false => &mut self.nowhere,
                };
                if !list.iter().any(|u: &UntracedTurn| u.member == m) {
                    list.push(UntracedTurn {
                        member: m,
                        shape: self.shapes[m],
                        name: names[m].clone(),
                        why,
                        core: self.least,
                        own: is_own,
                    });
                }
            }
        }
        untraced
    }

    /// What member `m` takes up on all of these `rounds`, or, of the `least`, has at every angle of them (`None`: nothing).
    /// `placed`: its solid where it does not turn with others. `Err`: why that is not known. Each is built once.
    pub(crate) fn turned(
        &mut self,
        at: At,
        (m, placed): (usize, Handle),
        rounds: &[usize],
        backend: &mut impl GeometryBackend,
    ) -> Result<Option<Handle>, String> {
        let Some((&last, inner)) = rounds.split_last() else {
            return Ok(Some(self.drawn.get(&m).copied().unwrap_or(placed)));
        };
        let this = (m, rounds.to_vec());
        if let Some(known) = self.bodies.get(&this) {
            return Ok(*known);
        }
        self.bodies.insert(this.clone(), None);
        let (design, graph, _) = at;
        let failed = |e: crate::geom::GeometryError| format!("the kernel failed: {}", e.message);
        let turn = &self.turns.all[last];
        let (is_own, iface) = (turn.member == m && inner.is_empty(), turn.iface);
        let world = (turn.axis).ok_or("its thread's solved world frame cannot be derived");
        let body = if is_own {
            let shape = graph.parts[m].shape;
            let frame = interface_member_frame(design, iface, shape).ok().flatten();
            let frame = frame.ok_or("its thread frame cannot be derived")?;
            let world = world?;
            if self.least {
                let solid = self.drawn.get(&m).or(self.alone.get(&m)).copied();
                build_turn_core(design, (shape, solid), (&frame, &world), backend)
                    .map_err(failed)?
            } else {
                let bands = turn_envelope_bands(design, shape, &frame)?;
                Some(build_bands(backend, &bands, &world).map_err(failed)?)
            }
        } else {
            let world = world?;
            match self.turned(at, (m, placed), inner, backend)? {
                Some(body) if self.least => kept(backend, body, &world).map_err(failed)?,
                Some(body) => Some(swept(backend, body, &world).map_err(failed)?),
                None => None,
            }
        };
        self.bodies.insert(this, body);
        Ok(body)
    }

    /// The same members with what they have at every angle, for a proof: `placements` are the members as they stand to those
    /// that share no turn with them.
    pub fn at_every_angle(
        &self,
        at: At,
        placements: &Placements,
        backend: &mut impl GeometryBackend,
    ) -> Standing {
        let mut least = Standing {
            least: true,
            bodies: BTreeMap::new(),
            ..self.clone()
        };
        least.fill(at, placements, backend);
        // (Of a part in two threads at once nobody knows which one turns it.)
        for (m, body) in least.bodies.iter_mut().map(|((m, _), body)| (*m, body)) {
            let own = least.turns.all.iter().filter(|t| t.member == m);
            *body = body.filter(|_| own.count() < 2);
        }
        least
    }

    /// Member `m` as it is for a body that shares these turns with it; `placed`: as it is among the placements. `None`:
    /// it has no solid, or (of the `least`) nobody knows what of it is there.
    pub(crate) fn within(
        &self,
        m: usize,
        shared: &[usize],
        placed: Option<Handle>,
    ) -> Option<Handle> {
        if self.turns.all.is_empty() {
            return placed;
        }
        let rounds = self.turns.rounds([m; 2], shared);
        if rounds.is_empty() {
            return self.drawn.get(&m).copied().or(placed);
        }
        match self.bodies.get(&(m, rounds)) {
            Some(&known) if known.is_some() || self.least => known,
            _ => placed,
        }
    }

    /// Member `m` as it stands to what is fixed to both `to`.
    pub fn solid(&self, m: usize, to: On, placed: Option<Handle>) -> Option<Handle> {
        match self.is_trivial() && !self.least {
            true => placed,
            false => self.within(m, &self.turns.shared([m; 2], to), placed),
        }
    }

    /// What the `solid` of a piece of hardware takes up on these [rounds](Turns::rounds), or, of the `least`, has at every angle
    /// of them (`None`: nothing).
    pub(crate) fn piece(
        &self,
        rounds: &[usize],
        solid: Handle,
        backend: &mut impl GeometryBackend,
    ) -> GeometryResult<Option<Handle>> {
        let mut axes = rounds.iter().filter_map(|&k| self.turns.all[k].axis);
        axes.try_fold(Some(solid), |solid, axis| match solid {
            Some(solid) if self.least => kept(backend, solid, &axis),
            Some(solid) => swept(backend, solid, &axis).map(Some),
            None => Ok(None),
        })
    }

    /// Whether every two members stand to each other as the placements have them.
    pub fn is_trivial(&self) -> bool {
        self.drawn.is_empty()
    }

    /// The members with these shapes.
    pub(crate) fn members(&self, shapes: [ShapeId; 2]) -> Option<On> {
        let [a, b] = shapes.map(|shape| self.shapes.iter().position(|s| *s == shape));
        Some([a?, b?])
    }

    /// The `placements` with every member as it stands to what is fixed to both `to`.
    pub(crate) fn placements_to(&self, to: On, placements: &Placements) -> Placements {
        let mut all = placements.clone();
        for &m in self.drawn.keys() {
            let slots = all.iter_mut().filter(|(s, _)| *s == self.shapes[m]);
            slots.for_each(|slot| slot.1 = self.solid(m, to, Some(slot.1)).unwrap_or(slot.1));
        }
        all
    }

    /// Body before the turn envelope, for a screw at a known angle. A
    /// second turn acting on the body still needs its own envelope.
    pub(crate) fn at_entry(&self, m: usize) -> Option<Handle> {
        self.alone.get(&m).copied()
    }

    /// The solids of the members with those that turn together as they are drawn: a bolt has its head and its thread there.
    pub fn as_drawn(&self, solids: &[Option<Handle>]) -> Vec<Option<Handle>> {
        let all = solids.iter().enumerate();
        all.map(|(m, own)| self.drawn.get(&m).copied().or(*own))
            .collect()
    }

    /// On the view for retention: the members for a claim between the two members `of`, of the `solids` of the placements.
    /// Two that turn together are held by what turns with them as it is drawn, by anything else with what that has at every
    /// angle.
    pub(crate) fn between(
        &mut self,
        at: At,
        of: On,
        (solids, untraced, names): (&[Option<Handle>], &[UntracedTurn], &[String]),
        backend: &mut impl GeometryBackend,
    ) -> Between {
        let mut out = Between {
            solids: solids.to_vec(),
            at_their_angle: untraced.to_vec(),
            thinned: Vec::new(),
        };
        if self.is_trivial() {
            return out;
        }
        out.at_their_angle.clear();
        for (m, part) in at.1.parts.iter().enumerate() {
            let rounds = self.turns.onto([m; 2], of);
            let (Some(placed), false) = (solids[m], rounds.is_empty()) else {
                out.solids[m] = self.within(m, &self.turns.with([m; 2]), solids[m]);
                continue;
            };
            let is_own = rounds.len() == 1 && self.turns.all[rounds[0]].member == m;
            let told = |why: &str| UntracedTurn {
                member: m,
                shape: part.shape,
                name: names[m].clone(),
                why: why.into(),
                core: true,
                own: false,
            };
            match self
                .turned(at, (m, placed), &rounds, backend)
                .ok()
                .flatten()
            {
                None => {
                    let known = untraced.iter().find(|u| u.member == m && is_own);
                    let known = known.or_else(|| self.nowhere.iter().find(|u| u.member == m));
                    out.at_their_angle
                        .push(known.cloned().unwrap_or_else(|| told(NOWHERE)));
                    out.solids[m] = self.drawn.get(&m).copied().or(solids[m]);
                }
                Some(core) => {
                    out.solids[m] = Some(core);
                    if !is_own {
                        out.thinned
                            .push(told("not all of it is there at every angle"));
                    }
                }
            }
        }
        out
    }

    /// The bodies as they are drawn after `bend`, which is told all `placements`.
    pub(crate) fn redraw(
        &mut self,
        placements: &Placements,
        bend: &mut dyn FnMut(&mut Placements),
    ) {
        if self.is_trivial() && self.alone.is_empty() {
            return;
        }
        let mut own = placements.clone();
        for (m, drawn) in self.drawn.iter().chain(&self.alone) {
            let slots = own.iter_mut().filter(|(s, _)| *s == self.shapes[*m]);
            slots.for_each(|slot| slot.1 = *drawn);
        }
        bend(&mut own);
        for (m, drawn) in self.drawn.iter_mut().chain(&mut self.alone) {
            *drawn = placement_of(&own, self.shapes[*m]).unwrap_or(*drawn);
        }
    }

    /// What is said behind a collision of the members `a` and `b`, where a part is in it that a printed screw turns with it.
    pub(crate) fn at_some_angle(&self, [a, b]: [usize; 2]) -> String {
        let shared = self.turns.shared([a; 2], [b; 2]);
        let is_turned = |m: &usize| {
            let rounds = self.turns.rounds([*m; 2], &shared);
            rounds.iter().any(|&k| self.turns.all[k].member != *m)
        };
        let turned = [a, b].into_iter().filter(is_turned);
        let turned: Vec<String> = turned.map(|m| format!("part #{m}")).collect();
        match turned.is_empty() {
            true => String::new(),
            false => format!(
                " ({} at some angle of the printed screw it is fixed to)",
                turned.join(" and ")
            ),
        }
    }

    /// The first of the two members `a` and `b` that stands at its drawn angle only for the other one ([`UntracedTurn`]).
    pub fn note(&self, untraced: &[UntracedTurn], [a, b]: [usize; 2]) -> Option<String> {
        let shared = self.turns.shared([a; 2], [b; 2]);
        let turns =
            |m: usize| [a, b].contains(&m) && !self.turns.rounds([m; 2], &shared).is_empty();
        let of_one = untraced.iter().find(|u| turns(u.member));
        of_one.map(UntracedTurn::note)
    }
}

/// Whether a connector of this kind keeps two bodies in one place to each other: it holds them, or one sits in a pocket of
/// the other. (What only lies there, turns or slides does not stay.)
pub(crate) fn stays_on(kind: ConnectorKind) -> bool {
    crate::retention::is_rigid(kind)
        || matches!(kind, ConnectorKind::Nested | ConnectorKind::Dovetail { .. })
}
