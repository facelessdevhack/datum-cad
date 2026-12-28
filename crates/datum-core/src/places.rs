//! The places of the finished machine where a connector has its two parts joined, or a spring has
//! its two bearings. A place is a frame (mm, in the deliverable's coordinates): where the two mate
//! frames meet, or that of the spring's first bearing.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::Transform;
use crate::ir::{Connector, ConnectorKind, Design, Shape, ShapeId};
use crate::seating::Step;
use crate::span::Span;
use crate::spring::{SpringBindings, SpringEnd};
use crate::tree_walk::{walk, Frame};

/// The most places of one part of one connector or spring in one deliverable.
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
    /// The x axis is not compared: a spring may be turned about its axis.
    spin_free: bool,
    cells: BTreeMap<[i64; 9], Vec<Transform>>,
    len: usize,
}

fn values(t: &Transform, spin_free: bool) -> [f64; 9] {
    let x = [t.rot[0][0], t.rot[1][0], t.rot[2][0]];
    let [o, r] = [t.trans, if spin_free { [0.0; 3] } else { x }];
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
        let v = values(t, self.spin_free);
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
                let other = values(o, self.spin_free);
                (0..9).all(|k| (v[k] - other[k]).abs() <= near(k))
            };
            self.cells.get(&key).is_some_and(|c| c.iter().any(same))
        })
    }

    fn add(&mut self, t: Transform) {
        if !self.contains(&t) {
            let v = values(&t, self.spin_free);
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

/// What is counted at the places of the machine: a connector's hardware and adhesive, or a
/// spring.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Counted {
    Connector(usize),
    SpringSite(usize),
}

impl Counted {
    pub(crate) fn span(self, design: &Design) -> Option<Span> {
        match self {
            Counted::Connector(c) => design.connectors.get(c).map(|c| c.span),
            Counted::SpringSite(s) => design.spring_sites.get(s).map(|s| s.span),
        }
    }
}

/// `None` without mate frames: a connector without them has no hardware or adhesive.
fn sides(design: &Design, interfaces: [usize; 2]) -> Option<[Side; 2]> {
    let side = |interface: usize| {
        let frame = design.interfaces.get(interface)?.frame?;
        Some(Side {
            interface,
            frame: Transform::from_frame(&frame),
        })
    };
    let [a, b] = interfaces;
    Some([side(a)?, side(b)?])
}

/// How one deliverable joins the two sides.
struct Joint {
    /// The second side's frame, seen from the first's.
    twist: Transform,
    /// The places that the deliverable's own members make.
    own: Vec<Transform>,
}

/// `None` where the deliverable does not have the spring: then it says nothing of how the two
/// bearings stand to each other.
fn spring_joint(
    design: &Design,
    bindings: &SpringBindings<'_>,
    site: usize,
    poses: &[Transform],
) -> Option<Joint> {
    let site = design.spring_sites.get(site)?;
    let members = bindings.resolve(site).ok()??;
    let at = |interface: usize, member: usize| {
        let shape = bindings.member_shape(member)?;
        let frame = crate::assembly::interface_member_frame(design, interface, shape);
        Some(poses.get(member)?.compose(&frame.ok()??))
    };
    let SpringEnd::Located(a) = site.a;
    let first = at(a.interface, members.a)?;
    let second = at(site.b.interface, members.b)?;
    Some(Joint {
        twist: first.inverse().compose(&second),
        own: vec![first],
    })
}

/// The springs of one deliverable: each site with how it joins its bearings and the places found.
/// Two sites with one line of the list at one first bearing are one spring (one written again on a
/// copy): each keeps its own, a copy counts for the first site that reaches it.
fn count_springs(
    design: &Design,
    springs: Vec<(usize, Joint, Frames)>,
    made: &mut BTreeMap<Counted, usize>,
) {
    let mut taken: BTreeMap<crate::bom::LineKey, Frames> = BTreeMap::new();
    let mut counts = vec![0usize; springs.len()];
    for own in [true, false] {
        for ((si, joint, places), count) in springs.iter().zip(&mut counts) {
            let site = design.spring_sites.get(*si);
            let Some(key) = site.and_then(|s| crate::bom::site_line_key(design, s)) else {
                continue;
            };
            let taken = taken.entry(key).or_insert_with(|| Frames {
                spin_free: true,
                ..Frames::default()
            });
            let frames: Vec<&Transform> = match own {
                true => joint.own.iter().collect(),
                false => places.iter().collect(),
            };
            for frame in frames {
                if own || !taken.contains(frame) {
                    taken.add(*frame);
                    *count += 1;
                }
            }
        }
    }
    for ((si, ..), count) in springs.iter().zip(counts) {
        let most = made.entry(Counted::SpringSite(*si)).or_insert(0);
        *most = count.max(*most);
    }
}

/// At how many places each connector that needs hardware or adhesive, and each spring that is a
/// line of the list, is made in the deliverable of `roots` that has the most. What is made
/// nowhere is not listed; a spring that another site counts is listed with 0. `Err` with the first
/// whose places are too many to follow.
pub(crate) fn places_made(
    design: &Design,
    roots: &[ShapeId],
) -> Result<BTreeMap<Counted, usize>, Counted> {
    let needs = |c: &Connector| {
        c.kind == ConnectorKind::Glued || c.bought().next().is_some() || c.panel_nut.is_some()
    };
    let connectors = design.connectors.iter().enumerate();
    let connectors = connectors
        .filter(|(_, c)| needs(c) && crate::assembly::connector_is_located(design, c))
        .filter_map(|(ci, c)| Some((Counted::Connector(ci), sides(design, [c.a, c.b])?)));
    let springs = design.spring_sites.iter().enumerate();
    let springs = springs
        .filter(|(_, s)| crate::bom::site_line_key(design, s).is_some())
        .filter_map(|(si, s)| {
            let SpringEnd::Located(a) = s.a;
            let both = sides(design, [a.interface, s.b.interface])?;
            Some((Counted::SpringSite(si), both))
        });
    let counted: Vec<(Counted, [Side; 2])> = connectors.chain(springs).collect();
    let mut made = BTreeMap::new();
    if counted.is_empty() {
        return Ok(made);
    }
    // Per shape the sides (number in `counted`, side) that it provides.
    let mut provides: BTreeMap<ShapeId, Vec<(usize, usize)>> = BTreeMap::new();
    for (c, (_, both)) in counted.iter().enumerate() {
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
        let mut found: Vec<[Frames; 2]> = counted
            .iter()
            .map(|(of, _)| {
                let spin_free = matches!(of, Counted::SpringSite(_));
                [(); 2].map(|()| Frames {
                    spin_free,
                    ..Frames::default()
                })
            })
            .collect();
        let mut full = None;
        let mut record = |found: &mut Vec<[Frames; 2]>, id: ShapeId, at: &Transform| {
            for &(c, s) in provides.get(&id).into_iter().flatten() {
                let (of, both) = &counted[c];
                found[c][s].add(at.compose(&both[s].frame));
                if found[c][s].len > MAX_PLACES {
                    full.get_or_insert(*of);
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
        if let Some(of) = full {
            return Err(of);
        }
        if !whole {
            let most = |c: &usize| found[*c][0].len.max(found[*c][1].len);
            let worst = (0..counted.len()).max_by_key(most).unwrap_or(0);
            return Err(counted[worst].0);
        }
        let springs = counted
            .iter()
            .any(|c| matches!(c.0, Counted::SpringSite(_)));
        let bindings = springs.then(|| SpringBindings::new(design, &graph));
        let mut sprung = Vec::new();
        for (&(of, both), [a, b]) in counted.iter().zip(&found) {
            let joint = match of {
                Counted::Connector(ci) => {
                    // What the assembly itself joins is a place.
                    let edges = graph.edges.iter().filter(|e| e.connector == ci);
                    let own = edges.filter_map(|edge| {
                        let part = graph.parts.get(edge.a)?;
                        let interface = both[0].interface;
                        let frame =
                            crate::assembly::interface_member_frame(design, interface, part.shape);
                        Some(poses.get(edge.a)?.compose(&frame.ok()??))
                    });
                    let conn = &design.connectors[ci];
                    Some(Joint {
                        twist: crate::assembly::located_twist(design, conn, &[]),
                        own: own.collect(),
                    })
                }
                Counted::SpringSite(si) => bindings
                    .as_ref()
                    .and_then(|bindings| spring_joint(design, bindings, si, &poses)),
            };
            let Some(joint) = joint else {
                continue;
            };
            let mut places = Frames {
                spin_free: a.spin_free,
                ..Frames::default()
            };
            for &frame in &joint.own {
                places.add(frame);
            }
            for frame in a.iter() {
                if b.contains(&frame.compose(&joint.twist)) {
                    places.add(*frame);
                }
            }
            if let Counted::SpringSite(si) = of {
                sprung.push((si, joint, places));
            } else if places.len > 0 {
                let most = made.entry(of).or_insert(0);
                *most = places.len.max(*most);
            }
        }
        count_springs(design, sprung, &mut made);
    }
    Ok(made)
}
