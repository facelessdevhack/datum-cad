//! Each bolt that has a locator, with its nut, where it is when it is tight: against the parts that it does not hold together, and
//! its nut against the hardware beside it. (A thread overlaps what it is in, so the two parts that a bolt joins stay with the
//! mounting order, which also judges a bolt without a locator in each of its places.)

use super::{box_gap, finish_pair, member_box, PairCollision, APART_EPS};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::discharge::Status;
use crate::fitted::room::{Body, Place, Room};
use crate::fitted::{Piece, Placed};
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;

/// So many ways to turn a nut are tried.
const TURNS: usize = 24;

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

struct Task<'r> {
    body: &'r Body,
    /// A member, or another piece of hardware.
    other: Result<usize, &'r Body>,
    solid: Handle,
}

impl Task<'_> {
    /// What this place of the body takes of the room there. (Two nuts that are farther apart than their flats can be turned to miss
    /// each other, and so can a nut and a round piece.)
    fn most(&self, place: &Place) -> Handle {
        match (self.other, place.surely) {
            (Err(_), Some(surely)) => surely,
            _ => place.within,
        }
    }
}

/// Those that are not clear. `placed`: the screws and washers. `boxes`: of the `members`; a pair of which one has none is
/// measured in any case.
pub(super) fn check(
    placed: &[Placed],
    design: &Design,
    at: (&AssemblyGraph, &SolveResult),
    members: &[Option<Handle>],
    boxes: &[Option<BBox>],
    backend: &mut impl GeometryBackend,
) -> Vec<BoltCollision> {
    let mut room = Room::with(placed, design, at, members, backend);
    room.bodies.retain(|b| b.fitted.goes_with.fixed().is_some());
    let is_nut = |b: &Body| matches!(b.fitted.piece, Piece::Holder(_));
    let names = crate::assembly::member_display_names(design, at.0);
    let mut out = Vec::new();
    let mut tasks: Vec<Task> = Vec::new();
    for (k, body) in room.bodies.iter().enumerate() {
        if matches!(body.fitted.piece, Piece::Washer(_)) {
            // (They are judged beside this, against everything.)
            continue;
        }
        if let (true, Some(why)) = (body.places.is_empty(), &body.open) {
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
        let [into, clamped] = body.fitted.joins;
        for (m, &solid) in members.iter().enumerate() {
            let is_its_own = m == into || (m == clamped && !is_nut(body));
            let bounds = boxes.get(m).copied().flatten();
            if let Some(solid) = solid.filter(|_| !is_its_own && is_near(bounds)) {
                tasks.push(Task {
                    body,
                    other: Ok(m),
                    solid,
                });
            }
        }
        // (Two nuts are told once.)
        for (o, other) in room.bodies.iter().enumerate().filter(|_| is_nut(body)) {
            let is_asked = other.fitted.edge != body.fitted.edge && !(is_nut(other) && o < k);
            let ([place], None, true) = (&other.places[..], &other.open, is_asked) else {
                continue;
            };
            let solid = place.surely.unwrap_or(place.within);
            if is_near(member_box(backend, solid)) {
                tasks.push(Task {
                    body,
                    other: Err(other),
                    solid,
                });
            }
        }
    }
    let each = |t: &Task| {
        t.body
            .places
            .iter()
            .map(|p| (t.most(p), t.solid, true))
            .collect()
    };
    let pairs: Vec<Vec<(Handle, Handle, bool)>> = tasks.iter().map(each).collect();
    let measured = backend.exact_pairs(&pairs.concat(), APART_EPS);
    let mut measured = measured.into_iter();
    for (task, pairs) in tasks.iter().zip(&pairs) {
        let found = pairs
            .iter()
            .map(|_| finish_pair(0, 0, false, measured.next()));
        let found: Vec<PairCollision> = found.collect();
        if found.iter().any(|p| p.status != Status::Pass) {
            out.extend(judge(&room, task, found, &names, backend));
        }
    }
    out
}

/// The name of a piece with the part that it is on.
fn told(body: &Body, names: &[String]) -> String {
    body.told(None, &names[body.part(None)])
}

/// What is so of a body that is not clear of the other one everywhere: `found` in each of its places. `None`: it is
/// clear.
fn judge<B: GeometryBackend>(
    room: &Room,
    task: &Task,
    found: Vec<PairCollision>,
    names: &[String],
    backend: &mut B,
) -> Option<BoltCollision> {
    let body = task.body;
    let other = match task.other {
        Ok(m) => format!("`{}` (part #{m})", names[m]),
        Err(other) => told(other, names),
    };
    let with = |solid: Handle, backend: &mut B| {
        let measured = backend.exact_pairs(&[(solid, task.solid, true)], APART_EPS);
        finish_pair(0, 0, false, measured.into_iter().next())
    };
    let (mut clear, mut hits, mut open) = (0, Vec::new(), Vec::new());
    for (place, most) in body.places.iter().zip(found) {
        let least = match place.surely {
            _ if most.status == Status::Pass => {
                clear += 1;
                continue;
            }
            Some(surely) if surely == task.most(place) => most,
            Some(surely) => with(surely, backend),
            None => {
                open.push("it comes near that".to_string());
                continue;
            }
        };
        match least.status {
            Status::Fail => hits.push(least),
            Status::Pass => {
                // (A nut is turned as it fits.)
                let face = place.face.filter(|_| task.other.is_ok());
                let turned = face.map(|face| room.turned(body, face, TURNS, backend));
                let mut turned = turned.into_iter().flatten();
                match turned.any(|nut| with(nut, backend).status == Status::Pass) {
                    true => clear += 1,
                    false => {
                        open.push("no way to turn it was found in which it fits there".to_string())
                    }
                }
            }
            Status::Indeterminate => open.push(least.detail),
        }
    }
    let all = body.places.len();
    if clear == all && body.open.is_none() {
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
