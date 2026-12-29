//! Each bolt that has a locator, with its nut, where it is when it is tight: against the parts that it does not hold together, and
//! its nut against the hardware beside it. (A thread overlaps what it is in, so the two parts that a bolt joins stay with the
//! mounting order, which also judges a bolt without a locator in each of its places.)

use super::{box_gap, finish_pair, member_box, PairCollision, Standing, APART_EPS};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::discharge::Status;
use crate::fitted::room::{Body, Place, Room};
use crate::fitted::{Piece, Placed};
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;
use std::collections::{BTreeMap, BTreeSet};

/// So many ways to turn a nut are tried.
const TURNS: usize = 24;

/// So many are measured at most for nuts that stand beside each other.
const MAX_MEASURED: usize = 4000;

/// So many turns are looked at in one search at most.
const MAX_STEPS: usize = 1_000_000;

/// A bolt or nut that is not clear of something.
#[derive(Clone, Debug, PartialEq)]
pub struct BoltCollision {
    /// Both, as the report names them.
    pub names: [String; 2],
    /// Volume (mm³) that the two share, where it was measured.
    pub measured: Option<f64>,
    pub status: Status,
    pub detail: String,
}

/// A screw or nut beside something else.
struct Task {
    /// Into the bodies of the room.
    body: usize,
    /// A member, or another piece of hardware: into those bodies.
    other: Result<usize, usize>,
    /// Where that may be.
    places: Vec<Place>,
}

type OfMembers<'a> = (
    &'a [Option<Handle>],
    &'a [Option<Handle>],
    &'a [Option<BBox>],
);

/// Those that are not clear, of the pairs that go along with these `shared` turns both, and no others. `placed`: the screws and
/// washers. `drawn`: the members as they are drawn; `placements`: as they are among those; `boxes`: of these; a pair of which one
/// has none is measured in any case. What a printed screw turns against the other one is taken at every angle, washers, too.
pub(super) fn check(
    placed: &[Placed],
    design: &Design,
    at: (&AssemblyGraph, &SolveResult),
    (drawn, placements, boxes): OfMembers,
    (standing, shared): (&Standing, &[usize]),
    backend: &mut impl GeometryBackend,
) -> Vec<BoltCollision> {
    let mut room = Room::with(placed, design, at, drawn, backend);
    room.bodies.retain(|b| b.fitted.goes_with.fixed().is_some());
    room.turn(standing, shared, backend);
    let is_here = |on, other| standing.turns.shared(on, other) == shared;
    let names = crate::assembly::member_display_names(design, at.0);
    let mut out = Vec::new();
    let mut tasks: Vec<Task> = Vec::new();
    for (k, body) in room.bodies.iter().enumerate() {
        if !body.turned && matches!(body.fitted.piece, Piece::Washer(_)) {
            // (They are judged beside this, against everything.)
            continue;
        }
        if let (true, true, Some(why)) = (shared.is_empty(), body.places.is_empty(), &body.open) {
            out.push(BoltCollision {
                names: [told(body, &names), "the other parts".to_string()],
                measured: None,
                status: Status::Indeterminate,
                detail: format!("{why}; left indeterminate"),
            });
        }
        let own: Vec<Option<BBox>> = (body.places.iter())
            .map(|p| member_box(backend, p.within))
            .collect();
        let is_near = |other: Option<BBox>| own.iter().any(|own| box_gap(own, &other).is_none());
        let on = body.fitted.joins;
        let [into, clamped] = on;
        for m in (0..drawn.len()).filter(|&m| is_here(on, [m; 2])) {
            let is_its_own = m == into || (m == clamped && !is_nut(body));
            let bounds = boxes.get(m).copied().flatten();
            let solid = standing.within(m, shared, placements[m]);
            if let Some(solid) = solid.filter(|_| !is_its_own && is_near(bounds)) {
                tasks.push(Task {
                    body: k,
                    other: Ok(m),
                    places: vec![Place::exact(solid, Vec::new())],
                });
            }
        }
        // (Two nuts are told once.)
        for (o, other) in room.bodies.iter().enumerate() {
            let is_asked = match [body.turned, other.turned] {
                [true, both] => !(both && o < k),
                [false, turned] => !turned && is_nut(body) && !(is_nut(other) && o < k),
            };
            let is_asked = is_asked && other.fitted.edge != body.fitted.edge;
            let is_asked = is_asked && is_here(on, other.fitted.joins);
            let mut each = other.places.iter();
            if is_asked
                && other.open.is_none()
                && each.any(|p| is_near(member_box(backend, p.within)))
            {
                tasks.push(Task {
                    body: k,
                    other: Err(o),
                    places: other.places.clone(),
                });
            }
        }
    }
    let pairs: Vec<Vec<(Handle, Handle, bool)>> = (tasks.iter())
        .map(|t| {
            let own = room.bodies[t.body].places.iter();
            let each = own.flat_map(|p| t.places.iter().map(|q| (p.within, q.within, true)));
            each.collect()
        })
        .collect();
    let measured = backend.exact_pairs(&pairs.concat(), APART_EPS);
    let mut measured = measured.into_iter();
    let mut turns = Turns::default();
    for (task, pairs) in tasks.iter().zip(&pairs) {
        let found = pairs
            .iter()
            .map(|_| finish_pair(0, 0, false, measured.next()));
        let found: Vec<PairCollision> = found.collect();
        if found.iter().any(|p| p.status != Status::Pass) {
            out.extend(judge(&room, task, found, &names, &mut turns, backend));
        }
    }
    out.extend(turns.none_found(&room, drawn, &names, backend));
    out
}

fn is_nut(body: &Body) -> bool {
    matches!(body.fitted.piece, Piece::Holder(_))
}

/// The name of a piece with the part that it is on.
fn told(body: &Body, names: &[String]) -> String {
    body.told(None, &names[body.part(None)])
}

fn is_clear(pairs: &[(Handle, Handle, bool)], backend: &mut impl GeometryBackend) -> bool {
    let measured = backend.exact_pairs(pairs, APART_EPS);
    let mut each = measured
        .into_iter()
        .map(|m| finish_pair(0, 0, false, Some(m)));
    each.all(|p| p.status == Status::Pass)
}

/// What is so of a body that is not clear of the other one everywhere: `found` in each of the places of both. `None`: it is
/// clear, or it is a nut that has to be turned for that, which is put into `turns`.
fn judge<B: GeometryBackend>(
    room: &Room,
    task: &Task,
    found: Vec<PairCollision>,
    names: &[String],
    turns: &mut Turns,
    backend: &mut B,
) -> Option<BoltCollision> {
    let body = &room.bodies[task.body];
    let other = match task.other {
        Ok(m) => format!("`{}` (part #{m})", names[m]),
        Err(o) => told(&room.bodies[o], names),
    };
    let all = found.len();
    let (mut hits, mut open, mut to_turn) = (Vec::new(), Vec::new(), Vec::new());
    let own = body.places.iter().enumerate();
    let each = own.flat_map(|p| task.places.iter().enumerate().map(move |q| (p, q)));
    for (((i, p), (j, q)), most) in each.zip(found) {
        let least = match (p.surely, q.surely) {
            _ if most.status == Status::Pass => continue,
            (Some(x), Some(y)) if (x, y) == (p.within, q.within) => most,
            (Some(x), Some(y)) => {
                let measured = backend.exact_pairs(&[(x, y, true)], APART_EPS);
                finish_pair(0, 0, false, measured.into_iter().next())
            }
            _ => {
                open.push("it comes near that".to_string());
                continue;
            }
        };
        match least.status {
            Status::Fail => hits.push(least),
            Status::Pass if body.turned => open.push("it comes near that".to_string()),
            Status::Pass => to_turn.push((i, j)),
            Status::Indeterminate => open.push(least.detail),
        }
    }
    if hits.is_empty() && open.is_empty() && body.open.is_none() {
        for (i, j) in to_turn {
            let own = turns.nut((task.body, i));
            match task.other {
                Err(o) if task.places[j].face.is_some() => {
                    let other = turns.nut((o, j));
                    turns.beside.push([own, other]);
                }
                _ => turns.nuts[own]
                    .beside
                    .push((other.clone(), task.places[j].within)),
            }
        }
        return None;
    }
    let (status, measured, detail) = match hits.pop() {
        Some(hit) if hits.len() + 1 == all && body.open.is_none() => {
            (Status::Fail, hit.measured, hit.detail)
        }
        _ => {
            let why = body.open.as_ref().or(open.first()).cloned();
            let why = why.unwrap_or_else(|| {
                "it may be on one of several faces of its part, and not on each of them it is clear".into()
            });
            (
                Status::Indeterminate,
                None,
                format!("{why}; left indeterminate"),
            )
        }
    };
    Some(BoltCollision {
        names: [told(body, names), other],
        measured,
        status,
        detail,
    })
}

/// A nut in one of its places that has to be turned to fit.
struct Nut {
    /// Into the bodies of the room, and which of the places of that.
    of: (usize, usize),
    /// What stands still beside it, by its name.
    beside: Vec<(String, Handle)>,
}

/// The nuts that fit only if they are turned: each has one turn for everything round it.
#[derive(Default)]
struct Turns {
    nuts: Vec<Nut>,
    /// Two of them that are in each other's way at some turns.
    beside: Vec<[usize; 2]>,
}

impl Turns {
    /// The number of this one.
    fn nut(&mut self, of: (usize, usize)) -> usize {
        let known = self.nuts.iter().position(|n| n.of == of);
        known.unwrap_or_else(|| {
            self.nuts.push(Nut {
                of,
                beside: Vec::new(),
            });
            self.nuts.len() - 1
        })
    }

    /// Those for which no turn was found.
    fn none_found(
        &self,
        room: &Room,
        members: &[Option<Handle>],
        names: &[String],
        backend: &mut impl GeometryBackend,
    ) -> Vec<BoltCollision> {
        let mut out = Vec::new();
        for near in together(self.nuts.len(), &self.beside) {
            let mark = backend.arena_mark();
            let fit = self.fit(&near, room, members, backend);
            let _ = backend.arena_truncate(mark);
            if fit {
                continue;
            }
            let nuts = near.iter().map(|&n| self.nuts[n].of.0);
            let nuts: BTreeSet<usize> = nuts.collect();
            let mut nuts = nuts.into_iter().map(|k| told(&room.bodies[k], names));
            let Some(first) = nuts.next() else { continue };
            let mut others: Vec<String> = nuts.collect();
            let they = match others.is_empty() {
                true => "it was found in which it fits",
                false => "them was found in which they fit",
            };
            let still = near.iter().flat_map(|&n| &self.nuts[n].beside);
            for (name, _) in still {
                if !others.contains(name) {
                    others.push(name.clone());
                }
            }
            out.push(BoltCollision {
                names: [first, others.join(" and ")],
                measured: None,
                status: Status::Indeterminate,
                detail: format!("no way to turn {they} there; left indeterminate"),
            });
        }
        out
    }

    /// Whether one turn for each of the nuts `near` each other was found in which all of them fit.
    fn fit(
        &self,
        near: &[usize],
        room: &Room,
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> bool {
        let turned: Vec<Vec<Handle>> = (near.iter())
            .map(|&n| {
                let (body, place) = self.nuts[n].of;
                let body = &room.bodies[body];
                let face = body.places[place].face;
                face.map_or(Vec::new(), |face| room.turned(body, face, TURNS, backend))
            })
            .collect();
        // (Its own part holds it in a pocket, too. One that it is in at every turn does not say which is right.)
        let in_its_part = |n: usize, turn: usize, backend: &mut _| {
            let part = room.bodies[self.nuts[near[n]].of.0].fitted.joins[0];
            let part = members.get(part).copied().flatten();
            part.is_none_or(|part| is_clear(&[(turned[n][turn], part, true)], backend))
        };
        let mut of_part: BTreeMap<(usize, usize), bool> = BTreeMap::new();
        let mut alone: BTreeMap<(usize, usize), bool> = BTreeMap::new();
        let mut of_two: BTreeMap<[(usize, usize); 2], bool> = BTreeMap::new();
        let beside: Vec<[Option<usize>; 2]> = (self.beside.iter())
            .map(|both| both.map(|n| near.iter().position(|k| *k == n)))
            .collect();
        one_turn_each(
            &turned.iter().map(Vec::len).collect::<Vec<_>>(),
            |chosen, turn| {
                let n = chosen.len();
                let own = turned[n][turn];
                let is_free = *alone.entry((n, turn)).or_insert_with(|| {
                    let still = &self.nuts[near[n]].beside;
                    let pairs: Vec<_> = still.iter().map(|(_, s)| (own, *s, true)).collect();
                    is_clear(&pairs, backend)
                });
                if !is_free {
                    return Some(false);
                }
                let mut fits = |turn: usize, backend: &mut _| {
                    let known = of_part.entry((n, turn));
                    *known.or_insert_with(|| in_its_part(n, turn, backend))
                };
                if !fits(turn, backend) && (0..turned[n].len()).any(|t| fits(t, backend)) {
                    return Some(false);
                }
                for (o, &other) in chosen.iter().enumerate() {
                    let is_it = |both: &&[Option<usize>; 2]| {
                        **both == [Some(o), Some(n)] || **both == [Some(n), Some(o)]
                    };
                    if !beside.iter().any(|both| is_it(&both)) {
                        continue;
                    }
                    if of_two.len() > MAX_MEASURED {
                        return None;
                    }
                    let clear = of_two.entry([(o, other), (n, turn)]);
                    let clear = clear
                        .or_insert_with(|| is_clear(&[(turned[o][other], own, true)], backend));
                    if !*clear {
                        return Some(false);
                    }
                }
                Some(true)
            },
        )
        .is_some()
    }
}

/// The numbers below `count`, those together that are linked, each group in order.
fn together(count: usize, links: &[[usize; 2]]) -> Vec<Vec<usize>> {
    let mut group: Vec<usize> = (0..count).collect();
    for both in links {
        let [a, b] = both.map(|n| group[n]);
        for g in &mut group {
            if *g == a.max(b) {
                *g = a.min(b);
            }
        }
    }
    let of = |g: usize| (0..count).filter(|&n| group[n] == g).collect();
    (0..count).filter(|&n| group[n] == n).map(of).collect()
}

/// One of so many turns for each nut. `fits`: whether the next one fits at this turn beside those that are `chosen` already;
/// `None` ends the search.
fn one_turn_each(
    turns: &[usize],
    mut fits: impl FnMut(&[usize], usize) -> Option<bool>,
) -> Option<Vec<usize>> {
    let mut chosen: Vec<usize> = Vec::new();
    let (mut from, mut steps) = (0, 0);
    while let Some(&count) = turns.get(chosen.len()) {
        let mut found = None;
        for turn in from..count {
            steps += 1;
            if steps > MAX_STEPS {
                return None;
            }
            if fits(&chosen, turn)? {
                found = Some(turn);
                break;
            }
        }
        match found {
            Some(turn) => {
                chosen.push(turn);
                from = 0;
            }
            None => from = chosen.pop()? + 1,
        }
    }
    Some(chosen)
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a turn that suits the first nut and leaves none for the last is given up for another one, numbers that are
    // linked by others are one group, and a search without an answer ends; fails_when=the first turn that fits is kept, or every
    // way is tried; why_new=nuts were turned for one neighbour at a time; seam=none; no_claim=which of several answers is found
    #[test]
    fn a_turn_for_each_nut_is_looked_for_in_all_of_them() {
        // Neighbours need turns that differ by two; the last one has one turn.
        let two_apart = |chosen: &[usize], turn: usize| {
            let is_last = chosen.len() == 2;
            Some(chosen.last().is_none_or(|t| turn.abs_diff(*t) == 2) && (!is_last || turn == 5))
        };
        let found = one_turn_each(&[6; 3], two_apart).expect("a way");
        assert_eq!((found[0].abs_diff(found[1]), found[1], found[2]), (2, 3, 5));
        assert_eq!(one_turn_each(&[6, 0, 6], two_apart), None);
        assert_eq!(one_turn_each(&[6; 2], |_, _| None), None);
        // (24^20 ways.)
        let never = |chosen: &[usize], _: usize| Some(chosen.len() < 19);
        assert_eq!(one_turn_each(&[24; 20], never), None);
        let links = [[3, 1], [4, 3]];
        assert_eq!(together(5, &links), [vec![0], vec![1, 3, 4], vec![2]]);
        assert_eq!(together(0, &[]), Vec::<Vec<usize>>::new());
    }
}
