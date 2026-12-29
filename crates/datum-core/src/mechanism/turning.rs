//! What turns with a printed screw. Nobody knows at which angle one ends, and what is fixed to it ends at the same one:
//! the part with the thread and all that is fixed to it are one TURNING UNIT. Two bodies of a unit stand to each other as
//! they are drawn; to every other body each of them is somewhere in its turn about the axis of the thread.

use super::{build_bands, build_turn_core, screwed_members, turn_envelope_bands};
use super::{EnvelopeBand, Transform, UntracedTurn};
use crate::assembly::{
    interface_member_frame, world_interface_frame, AssemblyEdge, AssemblyGraph, SolveResult,
};
use crate::collide::{clip_polygon, MeshInstance};
use crate::geom::{placement_of, GeometryBackend, GeometryResult, Handle, Placements};
use crate::ir::{ConnectorKind, Design, ShapeId};
use std::borrow::Cow;
use std::collections::BTreeMap;

/// How far (mm) from the axis of a thread a joint may lie and still turn about it.
const ON_AXIS_MM: f64 = 1e-4;

/// Into how many pieces along the axis the outline of a turned body is cut, beside where it has a flat face.
const SLICES: usize = 16;
/// How many flat faces across the axis are told apart.
const FLATS: usize = 64;
/// Two of them this near to each other (mm) are one.
const SAME_CUT: f64 = 1e-6;
/// Of a ring that is narrower than this (mm) it is not asked whether it is in the body.
const NARROW_MM: f64 = 0.02;
/// So many pieces of the surface in a slice are held one by one at most.
const MERGED: usize = 512;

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
    /// The machine holds the part at a second place, so what is fixed to it does not turn. It is taken at every angle itself,
    /// for all others.
    pub held: bool,
}

/// All of a deliverable, in the order of its connectors.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Turns(pub Vec<Turn>);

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

/// All that the `solid` takes up in one turn about the `axis`, or a little more.
pub(crate) fn swept(
    backend: &mut impl GeometryBackend,
    solid: Handle,
    axis: &Transform,
) -> GeometryResult<Handle> {
    match backend.coarse_mesh(solid).map(|m| outlines(&m, axis)) {
        Some([bands, _]) if !bands.is_empty() => build_bands(backend, &bands, axis),
        _ => Err(crate::geom::GeometryError::new("it has no mesh")),
    }
}

/// What the `solid` has at every angle about the `axis`, or a little less. `None`: nothing, or nobody knows.
fn kept(
    backend: &mut impl GeometryBackend,
    solid: Handle,
    axis: &Transform,
) -> GeometryResult<Option<Handle>> {
    let bands = backend.coarse_mesh(solid).map(|m| outlines(&m, axis));
    match bands {
        Some([_, bands]) if !bands.is_empty() => build_bands(backend, &bands, axis).map(Some),
        _ => Ok(None),
    }
}

/// How near the convex polygon comes to the origin, seen along the third coordinate.
fn nearest(polygon: &[[f64; 3]]) -> f64 {
    let edges = || (0..polygon.len()).map(|k| (polygon[k], polygon[(k + 1) % polygon.len()]));
    let sides = edges().map(|(p, q)| p[0] * q[1] - p[1] * q[0]);
    let (low, high) = sides.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), s| {
        (low.min(s), high.max(s))
    });
    if low > 0.0 || high < 0.0 {
        return 0.0;
    }
    let to_edge = |(p, q): ([f64; 3], [f64; 3])| {
        let d = [q[0] - p[0], q[1] - p[1]];
        let along = -(p[0] * d[0] + p[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-30);
        let along = along.clamp(0.0, 1.0);
        (p[0] + along * d[0]).hypot(p[1] + along * d[1])
    };
    edges().map(to_edge).fold(f64::INFINITY, f64::min)
}

/// What the body of the mesh takes up in one turn about the `axis`, and what it has there at every angle, both in slices across
/// that. A ring in a slice that nothing of the surface comes into at any angle is all in the body, or all beside it.
fn outlines(mesh: &MeshInstance, axis: &Transform) -> [Vec<EnvelopeBand>; 2] {
    let faces = mesh.triangles(&axis.inverse());
    let span = |f: &[[f64; 3]; 3]| {
        let z = f.map(|p| p[2]);
        [z[0].min(z[1]).min(z[2]), z[0].max(z[1]).max(z[2])]
    };
    let is_flat = |f: &[[f64; 3]; 3]| span(f)[1] - span(f)[0] <= SAME_CUT;
    let mut flats: Vec<f64> = faces
        .iter()
        .filter(|f| is_flat(f))
        .map(|f| span(f)[0])
        .collect();
    flats.sort_by(f64::total_cmp);
    flats.dedup_by(|b, a| *b - *a <= SAME_CUT);
    let ends = faces.iter().map(span);
    let [low, high] = ends.fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], [a, b]| {
        [low.min(a), high.max(b)]
    });
    // (A flat face is where its triangles are, a round one up to the deviation beside them.)
    let is_face = |z: f64| flats.iter().any(|f| (f - z).abs() <= SAME_CUT);
    let off = mesh.mesh.farthest_reach();
    let ends = [low, high].map(|z| if is_face(z) { 0.0 } else { off });
    let mut cuts = if flats.len() > FLATS {
        Vec::new()
    } else {
        flats
    };
    cuts.extend((0..=SLICES).map(|k| low + (high - low) * k as f64 / SLICES as f64));
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|b, a| *b - *a <= SAME_CUT);
    // How far from the axis the surface is in each slice. (A flat face at the end of one is no wall of it.)
    let mut walls: Vec<Vec<[f64; 2]>> = vec![Vec::new(); cuts.len().saturating_sub(1)];
    for (t, face) in faces.iter().enumerate() {
        let ([from, to], own) = (span(face), mesh.mesh.reach(t as u32));
        let first = cuts
            .partition_point(|&z| z <= from + SAME_CUT)
            .saturating_sub(1);
        for (k, slice) in walls.iter_mut().enumerate().skip(first) {
            let (a, b) = (cuts[k], cuts[k + 1]);
            if a >= to - SAME_CUT {
                break;
            }
            let part = clip_polygon(&clip_polygon(face, |p| p[2] - a), |p| b - p[2]);
            if !part.is_empty() {
                let far = part.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max);
                // (To a millionth, so that slices of one prism are the same.)
                let [near, far] = [nearest(&part) - own, far + own].map(|r| r * 1e6);
                slice.push([near.floor() / 1e6, far.ceil() / 1e6]);
            }
            if slice.len() > MERGED {
                merge(slice);
            }
        }
    }
    let (mut most, mut least) = (Vec::new(), Vec::new());
    for (k, mut walls) in walls.into_iter().enumerate().filter(|(_, w)| !w.is_empty()) {
        let (z0, z1) = (cuts[k], cuts[k + 1]);
        merge(&mut walls);
        // The rings between the walls, from the axis on. (What is narrow counts as body for the one, as none for the other.)
        let from = std::iter::once(0.0).chain(walls.iter().map(|w| w[1]));
        let rings = from.zip(&walls).map(|(from, wall)| [from, wall[0]]);
        let rings: Vec<[f64; 2]> = rings.filter(|r| r[1] > r[0]).collect();
        let is_in = |[from, to]: &[f64; 2]| {
            let middle = axis.apply([0.5 * (from + to), 0.0, 0.5 * (z0 + z1)]);
            let is_asked = to - from > NARROW_MM;
            is_asked.then(|| mesh.around(middle)).flatten().map(|m| m.2)
        };
        let known: Vec<Option<bool>> = rings.iter().map(is_in).collect();
        let inside = |narrow: bool| {
            let known = rings.iter().zip(&known);
            let inside = known.filter(move |(_, is_in)| is_in.unwrap_or(narrow));
            inside.map(|(ring, _)| *ring)
        };
        least.push((z0 + off, z1 - off, inside(false).collect()));
        walls.extend(inside(true));
        merge(&mut walls);
        walls[0][0] = walls[0][0].max(0.0);
        most.push((z0, z1, walls));
    }
    let mut most = stacked(most);
    for b in &mut most {
        b.z0 -= if (b.z0 - low).abs() <= SAME_CUT {
            ends[0]
        } else {
            0.0
        };
        b.z1 += if (b.z1 - high).abs() <= SAME_CUT {
            ends[1]
        } else {
            0.0
        };
    }
    let mut least = stacked(least);
    least.retain(|b| b.z1 - b.z0 > SAME_CUT);
    [most, least]
}

/// Makes one of those that overlap or touch, in order.
fn merge(all: &mut Vec<[f64; 2]>) {
    all.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let mut out: Vec<[f64; 2]> = Vec::new();
    for &[from, to] in all.iter() {
        match out.last_mut() {
            Some(last) if from <= last[1] => last[1] = last[1].max(to),
            _ => out.push([from, to]),
        }
    }
    *all = out;
}

/// The rings of the slices as bands: slices on each other with the same rings are one.
fn stacked(slices: Vec<(f64, f64, Vec<[f64; 2]>)>) -> Vec<EnvelopeBand> {
    let mut out: Vec<(f64, f64, Vec<[f64; 2]>)> = Vec::new();
    for (z0, z1, rings) in slices {
        match out.last_mut() {
            Some((_, end, last)) if *end == z0 && *last == rings => *end = z1,
            _ => out.push((z0, z1, rings)),
        }
    }
    let bands = out.into_iter().flat_map(|(z0, z1, rings)| {
        rings
            .into_iter()
            .map(move |[r_in, r]| EnvelopeBand { z0, z1, r, r_in })
    });
    bands.collect()
}

impl Turns {
    pub fn of(design: &Design, graph: &AssemblyGraph, solved: &SolveResult) -> Turns {
        if design.screws.is_empty() {
            return Turns::default();
        }
        let turned = screwed_members(design, graph).into_iter();
        let turned = turned.filter(|t| t.0 < graph.parts.len());
        Turns(
            turned
                .map(|t| Turn::of(design, (graph, solved), t))
                .collect(),
        )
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
        let stands = |among: &[bool]| {
            let own = graph.edges.iter().find(|e| e.connector == connector);
            let other = own.map(|e| e.a + e.b - member);
            let is_place = |m: usize| design.is_place(graph.parts[m].shape);
            (0..n).any(|m| among[m] && (m == 0 || Some(m) == other || is_place(m)))
        };
        let nobody = vec![false; n];
        let mut along = joined(graph, member, &nobody, &|e| {
            joins(e) && !turns.contains(&e.connector)
        });
        let held = axis.is_none() || stands(&along);
        // What is fixed over a thread or a clamp on the same axis goes along where nothing else holds it. (What turns there or
        // lies there stays while the screw turns.)
        let mut more = !held;
        while more {
            let is_fixed = |e: &&AssemblyEdge| kind(e).is_some_and(stays_on);
            let mut across = (graph.edges.iter())
                .filter(|e| turns.contains(&e.connector))
                .filter(is_fixed);
            let next = across.find_map(|e| {
                let to = match [along[e.a], along[e.b]] {
                    [true, false] => e.b,
                    [false, true] => e.a,
                    _ => return None,
                };
                Some(joined(graph, to, &along, &joins)).filter(|beyond| !stands(beyond))
            });
            more = next.is_some();
            let beyond = next.unwrap_or_default();
            (along.iter_mut().zip(beyond)).for_each(|(a, b)| *a |= b);
        }
        let (round, along) = if held {
            let alone: Vec<bool> = (0..n).map(|m| m == member).collect();
            (alone.clone(), alone)
        } else {
            let out: Vec<bool> = along.iter().map(|a| !a).collect();
            let is_fixed = |e: &AssemblyEdge| joins(e) && kind(e).is_some_and(stays_on);
            (joined(graph, member, &out, &is_fixed), along)
        };
        Turn {
            member,
            iface,
            connector,
            axis,
            round,
            along,
            held,
        }
    }
}

impl Turns {
    /// The turns that take member `m` round for one that stands to `to` (`None`: to nobody that turns with it), the inner
    /// one first; of those about one axis the first. Of several threads of its own one counts: the last, but one that is free
    /// to turn before one that is not.
    fn rounds(&self, m: usize, to: Option<usize>) -> Vec<usize> {
        let is_apart = |t: &Turn| t.round[m] && !to.is_some_and(|to| t.along[to]);
        let mut all: Vec<usize> = (0..self.0.len())
            .filter(|&k| is_apart(&self.0[k]))
            .collect();
        let own = all.iter().copied().filter(|&k| self.0[k].member == m);
        let own = own.max_by_key(|&k| (!self.0[k].held, k));
        all.retain(|&k| self.0[k].member != m || Some(k) == own);
        all.sort_by_key(|&k| self.0[k].along.iter().filter(|a| **a).count());
        all.dedup_by(|b, a| {
            let both = self.0[*a].axis.zip(self.0[*b].axis);
            both.is_some_and(|(a, b)| is_on_axis(&a.inverse().compose(&b), [0.0, 0.0, 1.0]))
        });
        all
    }

    /// What member `m`, `drawn` like that, takes up on all of these `rounds`, or, on the view for retention, has at every
    /// angle of them (`None`: nothing). `Err`: why that is not known.
    fn body(
        &self,
        design: &Design,
        (graph, solved): (&AssemblyGraph, &SolveResult),
        (m, drawn): (usize, Handle),
        rounds: &[usize],
        backend: &mut impl GeometryBackend,
    ) -> Result<Option<Handle>, String> {
        let shape = graph.parts[m].shape;
        let failed = |e: crate::geom::GeometryError| format!("the kernel failed: {}", e.message);
        let mut body = None;
        for &k in rounds {
            let turn = &self.0[k];
            let is_own = turn.member == m;
            let own = is_own.then(|| interface_member_frame(design, turn.iface, shape).ok()?);
            if own == Some(None) {
                return Err("its thread frame cannot be derived".into());
            }
            let world = (turn.axis).ok_or("its thread's solved world frame cannot be derived")?;
            let at = || Some(solved.placement(m)?.inverse().compose(&world));
            let frame = own.flatten().or_else(at).ok_or("it has no place")?;
            if design.view_subset {
                let core = match (is_own, body) {
                    (true, None) => build_turn_core(design, shape, (&frame, &world), backend),
                    _ => kept(backend, body.unwrap_or(drawn), &world),
                };
                body = core.map_err(failed)?;
                match body {
                    Some(_) => continue,
                    None => return Ok(None),
                }
            }
            let swept = match (is_own, body) {
                (true, None) => {
                    let bands = turn_envelope_bands(design, shape, &frame)?;
                    build_bands(backend, &bands, &world)
                }
                _ => swept(backend, body.unwrap_or(drawn), &world),
            };
            body = Some(swept.map_err(failed)?);
        }
        Ok(body)
    }

    /// Whether one of the two members may stand at another angle to the other one than it is drawn.
    pub fn are_apart(&self, a: usize, b: usize) -> bool {
        !self.rounds(a, Some(b)).is_empty() || !self.rounds(b, Some(a)).is_empty()
    }

    /// Those that take what is fixed to both `on` round for one that stands to `to`.
    fn rounds_of_both(&self, on: [usize; 2], to: Option<usize>) -> Vec<usize> {
        let mut all = self.rounds(on[0], to);
        all.retain(|&k| self.0[k].round[on[1]]);
        all
    }
}

/// What `solid` takes up on turns about each of these `axes`, one after the other.
pub(crate) fn swept_about(
    axes: &[Transform],
    solid: Handle,
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Handle> {
    axes.iter()
        .try_fold(solid, |solid, axis| swept(backend, solid, axis))
}

/// Of a part that is no stop because of what turns it.
const NOWHERE: &str = "nothing of it is shown to be there at every angle";

/// The members of an assembly view with the turns of its printed screws. A body has more than one shape here: as it is
/// drawn for what turns with it, and for any other all that it takes up in a turn (on the view for retention: what it has
/// at every angle), which is the one among the placements.
#[derive(Clone, Debug, Default)]
pub struct Standing {
    turns: Turns,
    /// Of the members.
    shapes: Vec<ShapeId>,
    /// By member, of those that turn.
    drawn: BTreeMap<usize, Handle>,
    /// By member and the turns that take it round.
    bodies: BTreeMap<(usize, Vec<usize>), Handle>,
    /// Those of which nothing is there at every angle: they stop nobody.
    pub(crate) nowhere: Vec<UntracedTurn>,
}

/// [`Standing::between`].
pub(crate) struct Between {
    pub solids: Vec<Option<Handle>>,
    /// Those that are there at their modeled angle only.
    pub at_their_angle: Vec<UntracedTurn>,
    /// Those that are more than this at each angle, but not the same: what they do not hold may be held.
    pub thinned: Vec<UntracedTurn>,
}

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
        let names = crate::assembly::member_display_names(design, &graph);
        let n = graph.parts.len();
        let turns = Turns::of(design, &graph, &solved);
        let mut standing = Standing::default();
        let mut untraced = Vec::new();
        let mut members: Vec<usize> = Vec::new();
        let others = turns.0.iter().flat_map(|t| (0..n).filter(|&m| t.round[m]));
        for m in turns.0.iter().map(|t| t.member).chain(others) {
            if !members.contains(&m) {
                members.push(m);
            }
        }
        for m in members {
            let shape = graph.parts[m].shape;
            let Some(drawn) = placement_of(placements, shape) else {
                continue;
            };
            let is_own = turns.0.iter().any(|t| t.member == m);
            let mut each = vec![turns.rounds(m, None)];
            let goes_along = |t: &Turn| t.round[m] && (0..n).any(|o| o != m && t.along[o]);
            if turns.0.iter().any(goes_along) {
                standing.drawn.insert(m, drawn);
                for to in (0..n).filter(|&to| to != m) {
                    let rounds = turns.rounds(m, Some(to));
                    if !rounds.is_empty() && !each.contains(&rounds) {
                        each.push(rounds);
                    }
                }
            }
            for (k, rounds) in each.into_iter().enumerate() {
                let alone = rounds.len() == 1;
                let round = turns.body(design, (&graph, &solved), (m, drawn), &rounds, backend);
                let why = match round {
                    Ok(Some(body)) => {
                        if k == 0 {
                            let slots = placements.iter_mut().filter(|(s, _)| *s == shape);
                            slots.for_each(|slot| slot.1 = body);
                        }
                        standing.bodies.insert((m, rounds), body);
                        continue;
                    }
                    Ok(None) if is_own && alone => "nothing of it is kept at every angle".into(),
                    Ok(None) => NOWHERE.to_string(),
                    Err(why) => why,
                };
                let one = UntracedTurn {
                    member: m,
                    shape,
                    name: names[m].clone(),
                    why,
                    core: design.view_subset,
                    own: is_own,
                };
                // (That nothing is left of what turns with another one is no fault: it stops nobody.)
                let list = match is_own && alone || !design.view_subset {
                    true => &mut untraced,
                    false => &mut standing.nowhere,
                };
                if !list.iter().any(|u: &UntracedTurn| u.member == m) {
                    list.push(one);
                }
            }
        }
        standing.turns = turns;
        standing.shapes = graph.parts.iter().map(|p| p.shape).collect();
        (standing, untraced)
    }

    /// Member `m` as it stands to member `to`, where that is not as it is among the placements.
    pub fn to(&self, m: usize, to: usize) -> Option<Handle> {
        let drawn = self.drawn.get(&m)?;
        let rounds = self.turns.rounds(m, Some(to));
        match rounds.is_empty() {
            true => Some(*drawn),
            false if rounds == self.turns.rounds(m, None) => None,
            false => self.bodies.get(&(m, rounds)).copied(),
        }
    }

    /// The same without what a member takes up in a turn: [`Self::to`] has only those that stand to each other as they are drawn.
    pub(crate) fn for_certain(&self) -> Standing {
        Standing {
            bodies: BTreeMap::new(),
            ..self.clone()
        }
    }

    /// [`Self::to`] of the members with these shapes, both ways. `None`: both are as they are among the placements.
    pub(crate) fn both(&self, shapes: [ShapeId; 2]) -> Option<[Option<Handle>; 2]> {
        let [a, b] = shapes.map(|shape| self.shapes.iter().position(|s| *s == shape));
        let both = [self.to(a?, b?), self.to(b?, a?)];
        both.iter().any(Option::is_some).then_some(both)
    }

    /// Whether some two members stand to each other in another way than the placements have them.
    pub fn is_trivial(&self) -> bool {
        self.drawn.is_empty()
    }

    /// Whether what is fixed to both members of the one and to both of the other stand to each other as they are drawn, though
    /// a printed screw turns them.
    pub(crate) fn go_together(&self, on: [[usize; 2]; 2]) -> bool {
        let turns = |k: usize, to: Option<usize>| !self.turns.rounds_of_both(on[k], to).is_empty();
        !self.is_trivial()
            && (turns(0, None) || turns(1, None))
            && !turns(0, Some(on[1][0]))
            && !turns(1, Some(on[0][0]))
    }

    /// The `placements` with every member as it stands to member `to`.
    pub(crate) fn placements_to<'p>(
        &self,
        to: usize,
        graph: &AssemblyGraph,
        placements: &'p Placements,
    ) -> Cow<'p, Placements> {
        let mut all = Cow::Borrowed(placements);
        for (m, part) in graph.parts.iter().enumerate() {
            if let Some(own) = self.to(m, to) {
                let slots = all.to_mut().iter_mut().filter(|(s, _)| *s == part.shape);
                slots.for_each(|slot| slot.1 = own);
            }
        }
        all
    }

    /// [`Turns::are_apart`].
    pub(crate) fn are_apart(&self, a: usize, b: usize) -> bool {
        self.turns.are_apart(a, b)
    }

    /// Whether a printed screw takes member `m` round.
    pub(crate) fn is_round(&self, m: usize) -> bool {
        self.turns.0.iter().any(|t| t.round[m])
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
        &self,
        (design, graph, solved): (&Design, &AssemblyGraph, &SolveResult),
        of: [usize; 2],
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
        let turns = &self.turns.0;
        let both = |of_turn: &[bool]| of.iter().all(|&m| of_turn[m]);
        for (m, part) in graph.parts.iter().enumerate() {
            let all = self.turns.rounds(m, None);
            let rounds: Vec<usize> = (all.iter().copied())
                .filter(|&k| !both(&turns[k].along))
                .collect();
            // (Of the others only what is there at every angle of these.)
            let beside = turns.iter().filter(|t| both(&t.round) && !t.along[m]);
            let mut known = untraced.iter().chain(&self.nowhere);
            let known = known.find(|u| u.member == m).filter(|_| rounds == all);
            let mut core = match self.drawn.get(&m) {
                Some(&drawn) if rounds != all => {
                    let at = (graph, solved);
                    let body = self.turns.body(design, at, (m, drawn), &rounds, backend);
                    body.ok().flatten().or(rounds.is_empty().then_some(drawn))
                }
                _ => solids[m].filter(|_| known.is_none()),
            };
            let mut is_thinned = !rounds.is_empty() && !turns.iter().any(|t| t.member == m);
            for axis in beside.filter_map(|t| t.axis) {
                is_thinned = true;
                core = core.and_then(|own| kept(backend, own, &axis).ok()?);
            }
            let told = |why: &str| UntracedTurn {
                member: m,
                shape: part.shape,
                name: names[m].clone(),
                why: why.into(),
                core: true,
                own: false,
            };
            match core {
                None => {
                    let known = known.cloned();
                    out.at_their_angle
                        .push(known.unwrap_or_else(|| told(NOWHERE)));
                    out.solids[m] = self.drawn.get(&m).copied().or(solids[m]);
                }
                Some(core) => {
                    out.solids[m] = Some(core);
                    if is_thinned {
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
        graph: &AssemblyGraph,
        placements: &Placements,
        bend: &mut dyn FnMut(&mut Placements),
    ) {
        if self.is_trivial() {
            return;
        }
        let mut own = placements.clone();
        for (m, drawn) in &self.drawn {
            let slots = own.iter_mut().filter(|(s, _)| *s == graph.parts[*m].shape);
            slots.for_each(|slot| slot.1 = *drawn);
        }
        bend(&mut own);
        for (m, drawn) in &mut self.drawn {
            *drawn = placement_of(&own, graph.parts[*m].shape).unwrap_or(*drawn);
        }
    }

    /// The axes that a `solid` fixed to both members `on` is taken round, the inner one first, for one that stands to `to`.
    /// Empty: it stands there as it is drawn.
    pub(crate) fn axes(&self, on: [usize; 2], to: Option<usize>) -> Vec<Transform> {
        let rounds = self.turns.rounds_of_both(on, to).into_iter();
        rounds.filter_map(|k| self.turns.0[k].axis).collect()
    }

    /// What is said behind a collision of the members `a` and `b`, where a part is in it that a printed screw turns with it.
    pub(crate) fn at_some_angle(&self, [a, b]: [usize; 2]) -> String {
        let own = |m: usize, to: usize| {
            let turns = self.turns.rounds(m, Some(to));
            turns.iter().any(|&k| self.turns.0[k].member != m)
        };
        let turned = [(a, b), (b, a)].into_iter().filter(|&(m, to)| own(m, to));
        let turned: Vec<String> = turned.map(|(m, _)| format!("part #{m}")).collect();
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
        let turns = |m: usize, to: usize| !self.turns.rounds(m, Some(to)).is_empty();
        let is_it =
            |u: &&UntracedTurn| (u.member == a && turns(a, b)) || (u.member == b && turns(b, a));
        untraced.iter().find(is_it).map(UntracedTurn::note)
    }
}

/// Whether a connector of this kind keeps two bodies in one place to each other: it holds them, or one sits in a pocket of
/// the other. (What only lies there, turns or slides does not stay.)
pub(crate) fn stays_on(kind: ConnectorKind) -> bool {
    crate::retention::is_rigid(kind)
        || matches!(kind, ConnectorKind::Nested | ConnectorKind::Dovetail { .. })
}
