//! The places of the finished machine where a connector has its two parts joined. A place is the
//! frame (mm, in the deliverable's coordinates) at which the two mate frames meet.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::Transform;
use crate::ir::{Connector, ConnectorKind, Design, Shape, ShapeId};
use crate::seating::Step;
use crate::tree_walk::{walk, Frame};

/// The most places of one part of one connector in one deliverable.
const MAX_PLACES: usize = 1_000_000;
/// The most shapes and copies that are followed in one deliverable.
const MAX_STEPS: usize = 4_000_000;

/// Frames that are one where their origins are this near (mm) …
const ORIGIN: f64 = 1e-3;
/// … and their x and z axes this near.
const AXIS: f64 = 1e-6;

/// A set of frames: by the grid cell of origin, x axis and z axis. (The handedness of a frame is
/// not compared: a mirrored mate frame has the same origin, x and z.)
#[derive(Default)]
struct Frames {
    cells: BTreeMap<[i64; 9], Vec<Transform>>,
    len: usize,
}

fn values(t: &Transform) -> [f64; 9] {
    let [o, r] = [t.trans, [t.rot[0][0], t.rot[1][0], t.rot[2][0]]];
    let z = t.z_axis();
    [o[0], o[1], o[2], r[0], r[1], r[2], z[0], z[1], z[2]]
}

fn near(k: usize) -> f64 {
    if k < 3 {
        ORIGIN
    } else {
        AXIS
    }
}

/// The cell of value number `k`, `shift` off. Cells are a thousand times [`near`] wide, and round
/// numbers are in the middle of one.
fn cell(k: usize, value: f64, shift: f64) -> i64 {
    ((value + shift) / (1000.0 * near(k)) + 0.5).floor() as i64
}

impl Frames {
    fn contains(&self, t: &Transform) -> bool {
        let v = values(t);
        let lo: [i64; 9] = std::array::from_fn(|k| cell(k, v[k], -near(k)));
        let hi: [i64; 9] = std::array::from_fn(|k| cell(k, v[k], near(k)));
        let split: Vec<usize> = (0..9).filter(|&k| lo[k] != hi[k]).collect();
        (0..1u32 << split.len()).any(|choice| {
            let mut key = lo;
            for (bit, &k) in split.iter().enumerate() {
                if choice >> bit & 1 == 1 {
                    key[k] = hi[k];
                }
            }
            let same = |o: &Transform| {
                let other = values(o);
                (0..9).all(|k| (v[k] - other[k]).abs() <= near(k))
            };
            self.cells.get(&key).is_some_and(|c| c.iter().any(same))
        })
    }

    fn add(&mut self, t: Transform) {
        if !self.contains(&t) {
            let v = values(&t);
            let key = std::array::from_fn(|k| cell(k, v[k], 0.0));
            let cell = self.cells.entry(key);
            cell.or_insert_with(|| Vec::with_capacity(1)).push(t);
            self.len += 1;
        }
    }

    fn iter(&self) -> impl Iterator<Item = &Transform> {
        self.cells.values().flatten()
    }
}

/// A shape's place on the way down, `None` below a tool: that gives a part no material.
#[derive(Clone, Copy)]
struct Material<'d> {
    design: &'d Design,
    at: Option<Transform>,
}

impl Frame for Material<'_> {
    type Key = Option<[u64; 12]>;

    fn key(&self) -> Self::Key {
        self.at.key()
    }

    fn below(&self, shape: &Shape, step: Option<Transform>) -> Self {
        Material {
            at: self.at.below(shape, step),
            ..*self
        }
    }

    fn within(&self, shape: &Shape, input: usize) -> Self {
        let tool = crate::seating::step(self.design, shape, input) == Step::Tool;
        Material {
            at: self.at.filter(|_| !tool),
            ..*self
        }
    }
}

/// One side of a connector: its interface and that one's mate frame.
#[derive(Clone, Copy)]
struct Side {
    interface: usize,
    frame: Transform,
}

/// `None` for a connector without mate frames: none of those that have hardware or adhesive.
fn sides(design: &Design, conn: &Connector) -> Option<[Side; 2]> {
    let side = |interface: usize| {
        let frame = design.interfaces.get(interface)?.frame?;
        Some(Side {
            interface,
            frame: Transform::from_frame(&frame),
        })
    };
    crate::assembly::connector_is_located(design, conn)
        .then_some(())
        .and_then(|()| Some([side(conn.a)?, side(conn.b)?]))
}

/// At how many places each connector that needs hardware or adhesive is made in the deliverable of
/// `roots` that has the most. A connector that is made nowhere is not listed. `Err` with the first
/// connector whose places are too many to follow.
pub(crate) fn places_made(
    design: &Design,
    roots: &[ShapeId],
) -> Result<BTreeMap<usize, usize>, usize> {
    let needs = |c: &Connector| {
        c.kind == ConnectorKind::Glued || c.bought().next().is_some() || c.panel_nut.is_some()
    };
    let connectors: Vec<(usize, [Side; 2])> = design
        .connectors
        .iter()
        .enumerate()
        .filter(|(_, c)| needs(c))
        .filter_map(|(ci, c)| Some((ci, sides(design, c)?)))
        .collect();
    let mut made = BTreeMap::new();
    if connectors.is_empty() {
        return Ok(made);
    }
    // Per shape the sides (connector number here, side) that it provides.
    let mut provides: BTreeMap<ShapeId, Vec<(usize, usize)>> = BTreeMap::new();
    for (c, (_, both)) in connectors.iter().enumerate() {
        for (s, side) in both.iter().enumerate() {
            if let Some(i) = design.interfaces.get(side.interface) {
                provides.entry(i.face.shape).or_default().push((c, s));
            }
        }
    }
    // Which shapes have one of these in their material, and which have one below themselves:
    // only there is there more to follow. (Operands have smaller ids.)
    let mut has = vec![false; design.shapes.len()];
    let mut below = vec![false; design.shapes.len()];
    for (id, shape) in design.shapes.iter().enumerate() {
        let mut material = crate::seating::operands(design, shape).filter(|o| o.0 != Step::Tool);
        below[id] = material.any(|(_, i)| has[i.0]);
        has[id] = below[id] || provides.contains_key(&ShapeId(id));
    }
    let mut seen = BTreeSet::new();
    for &root in roots.iter().filter(|r| seen.insert(**r)) {
        let graph = crate::assembly::build_graph_for(design, root);
        // Only an assembly is solved: a part alone stands where it was built.
        let solved =
            crate::seating::is_union(design, root).then(|| crate::assembly::solve(design, &graph));
        let seated = crate::seating::seated_in(design, root);
        let poses: Vec<Transform> = graph
            .parts
            .iter()
            .map(|part| {
                let placed = solved.as_ref().and_then(|s| s.placement(part.index));
                let at = placed.or_else(|| seated.get(&part.shape).copied());
                at.unwrap_or(Transform::IDENTITY)
            })
            .collect();
        let mut found: Vec<[Frames; 2]> = connectors.iter().map(|_| Default::default()).collect();
        let mut full = None;
        let mut record = |found: &mut Vec<[Frames; 2]>, id: ShapeId, at: &Transform| {
            for &(c, s) in provides.get(&id).into_iter().flatten() {
                let (ci, both) = &connectors[c];
                found[c][s].add(at.compose(&both[s].frame));
                if found[c][s].len > MAX_PLACES {
                    full.get_or_insert(*ci);
                }
            }
        };
        let mut budget = MAX_STEPS;
        let mut whole = true;
        for (part, &pose) in graph.parts.iter().zip(&poses) {
            let start = Material {
                design,
                at: Some(pose),
            };
            whole &= walk(design, part.shape, start, &mut budget, |id, m| {
                let Some(at) = m.at else {
                    return false;
                };
                record(&mut found, id, &at);
                below.get(id.0) == Some(&true)
            });
        }
        // A group that was taken apart can have an interface as a whole.
        for &group in &graph.groups {
            record(&mut found, group, &Transform::IDENTITY);
        }
        if let Some(ci) = full {
            return Err(ci);
        }
        if !whole {
            let most = |c: &usize| found[*c][0].len.max(found[*c][1].len);
            let worst = (0..connectors.len()).max_by_key(most).unwrap_or(0);
            return Err(connectors[worst].0);
        }
        for ((ci, both), [a, b]) in connectors.iter().zip(&found) {
            let conn = &design.connectors[*ci];
            let twist = crate::assembly::located_twist(design, conn, &[]);
            let mut places = Frames::default();
            // What the assembly itself joins is a place.
            for edge in graph.edges.iter().filter(|e| e.connector == *ci) {
                let (Some(part), Some(pose)) = (graph.parts.get(edge.a), poses.get(edge.a)) else {
                    continue;
                };
                let interface = both[0].interface;
                let found = crate::assembly::interface_member_frame(design, interface, part.shape);
                if let Ok(Some(f)) = found {
                    places.add(pose.compose(&f));
                }
            }
            for frame in a.iter() {
                if b.contains(&frame.compose(&twist)) {
                    places.add(*frame);
                }
            }
            if places.len > 0 {
                let most = made.entry(*ci).or_insert(0);
                *most = places.len.max(*most);
            }
        }
    }
    Ok(made)
}
