//! How often the finished machine needs what a connector or a spring installs. A place is a kind of
//! hardware between two bodies at one frame (mm, in the deliverable's coordinates): where the two
//! mate frames meet, or the two bearings of a spring.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::Transform;
use crate::fitted::Piece;
use crate::ir::{Connector, ConnectorKind, Design, Shape, ShapeId};
use crate::seating::Step;
use crate::span::Span;
use crate::spring::{SpringBindings, SpringEnd};
use crate::taken_apart::{Layout, Machine};
use crate::tree_walk::{walk_more, Frame};

/// The most places of the parts of all connectors and springs together that are kept of one
/// deliverable.
const MAX_RECORDS: usize = 2_000_000;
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

/// One of the two sides of a place: the body and the frame there. The sense of the axis and the
/// turn about it are not part of it.
#[derive(Clone, Copy)]
struct End {
    body: ShapeId,
    at: [f64; 3],
    axis: [f64; 3],
}

impl End {
    fn new(body: ShapeId, frame: &Transform) -> Self {
        End {
            body,
            at: frame.trans,
            axis: frame.z_axis(),
        }
    }

    fn same(&self, other: &End) -> bool {
        let all =
            |a: [f64; 3], b: [f64; 3], by: f64| (0..3).all(|k| (a[k] - by * b[k]).abs() <= AXIS);
        self.body == other.body
            && (0..3).all(|k| (self.at[k] - other.at[k]).abs() <= ORIGIN)
            && (all(self.axis, other.axis, 1.0) || all(self.axis, other.axis, -1.0))
    }
}

/// Values by a pair of ends, either way round.
struct Pairs<V> {
    /// By the grid cell of the first end's origin.
    cells: BTreeMap<[i64; 3], Vec<usize>>,
    entries: Vec<([End; 2], V)>,
}

impl<V> Pairs<V> {
    fn new() -> Self {
        Pairs {
            cells: BTreeMap::new(),
            entries: Vec::new(),
        }
    }

    fn find(&self, [a, b]: &[End; 2]) -> Option<usize> {
        [a, b].into_iter().find_map(|end| {
            let lo: [i64; 3] = std::array::from_fn(|k| cell(k, end.at[k], -ORIGIN));
            let hi: [i64; 3] = std::array::from_fn(|k| cell(k, end.at[k], ORIGIN));
            (0..8u32).find_map(|choice| {
                let of = |k: usize| if choice >> k & 1 == 1 { hi[k] } else { lo[k] };
                if (0..3).any(|k| choice >> k & 1 == 1 && lo[k] == hi[k]) {
                    return None;
                }
                let near = self.cells.get(&std::array::from_fn(of))?;
                near.iter().copied().find(|&i| {
                    let [c, d] = &self.entries[i].0;
                    (a.same(c) && b.same(d)) || (a.same(d) && b.same(c))
                })
            })
        })
    }

    /// The value of `ends`, `new` where there was none.
    fn entry(&mut self, ends: [End; 2], new: impl FnOnce() -> V) -> &mut V {
        let i = self.find(&ends).unwrap_or_else(|| {
            let key = std::array::from_fn(|k| cell(k, ends[0].at[k], 0.0));
            let near = self.cells.entry(key);
            near.or_insert_with(|| Vec::with_capacity(1))
                .push(self.entries.len());
            self.entries.push((ends, new()));
            self.entries.len() - 1
        });
        &mut self.entries[i].1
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

/// One thing that the bill of materials counts.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Item {
    Adhesive,
    Line(crate::bom::LineKey),
}

/// What one connector or spring installs at each of its places.
pub(crate) fn installs(design: &Design, of: Counted) -> Vec<(Item, usize)> {
    let mut items: Vec<Item> = Vec::new();
    match of {
        Counted::Connector(c) => {
            let Some(connector) = design.connectors.get(c) else {
                return Vec::new();
            };
            let bought = crate::fitted::of(connector).filter_map(Piece::bought);
            let parts = bought.filter_map(|i| design.standard_parts.get(i));
            items.extend(parts.map(|p| Item::Line(crate::bom::line_key(p))));
            if connector.kind == ConnectorKind::Glued {
                items.push(Item::Adhesive);
            }
        }
        Counted::SpringSite(s) => {
            let site = design.spring_sites.get(s);
            let key = site.and_then(|s| crate::bom::site_line_key(design, s));
            items.extend(key.map(Item::Line));
        }
    }
    let mut counted: BTreeMap<Item, usize> = BTreeMap::new();
    for item in items {
        *counted.entry(item).or_default() += 1;
    }
    counted.into_iter().collect()
}

/// A connector or spring that can have places.
struct Statement {
    of: Counted,
    sides: [Side; 2],
    items: Vec<(Item, usize)>,
    /// The first statement that is written on the same shapes at the same frames. Statements
    /// written alike are each installed; written in another way (on a copy) they are one with what
    /// is there already.
    alike: usize,
}

/// A connector or spring that has places.
struct Placed {
    /// The first deliverable that has one.
    emit: usize,
    /// The most of each item that is counted for it in one deliverable.
    quantity: BTreeMap<Item, usize>,
}

/// What [`places_made`] found.
#[derive(Default)]
pub(crate) struct Made(BTreeMap<Counted, Placed>);

impl Made {
    /// How many of `item` are counted for `of`, which installs `once` at each place. Without a
    /// place it is what is written.
    pub(crate) fn quantity(&self, of: Counted, item: &Item, once: usize) -> usize {
        self.0
            .get(&of)
            .map_or(once, |p| p.quantity.get(item).copied().unwrap_or(0))
    }

    /// The first deliverable that has `of` at a place.
    pub(crate) fn first_emit(&self, of: Counted) -> Option<usize> {
        self.0.get(&of).map(|p| p.emit)
    }
}

/// Count one deliverable: at each place, the statements written alike that need the most.
fn count(statements: &[Statement], places: &Pairs<Vec<usize>>, emit: usize, made: &mut Made) {
    let mut here: BTreeMap<usize, BTreeMap<&Item, usize>> = BTreeMap::new();
    for (_, reaching) in &places.entries {
        let mut sums: BTreeMap<(&Item, usize), usize> = BTreeMap::new();
        for &s in reaching {
            here.entry(s).or_default();
            for (item, n) in &statements[s].items {
                *sums.entry((item, statements[s].alike)).or_default() += n;
            }
        }
        let mut most: BTreeMap<&Item, (usize, usize)> = BTreeMap::new();
        for (&(item, alike), &n) in &sums {
            let best = most.entry(item).or_insert((n, alike));
            if n > best.0 {
                *best = (n, alike);
            }
        }
        for &s in reaching {
            for (item, n) in &statements[s].items {
                if most.get(item).is_some_and(|m| m.1 == statements[s].alike) {
                    *here.entry(s).or_default().entry(item).or_default() += n;
                }
            }
        }
    }
    for (s, quantity) in here {
        let placed = made.0.entry(statements[s].of).or_insert_with(|| Placed {
            emit,
            quantity: BTreeMap::new(),
        });
        for (item, n) in quantity {
            let most = placed.quantity.entry(item.clone()).or_default();
            *most = n.max(*most);
        }
    }
}

/// The connectors and springs that need hardware or adhesive, and at how many places of the
/// deliverables (`roots`, each with the number of its `emit`). `Err` with the one with the most
/// places where these are too many to follow.
pub(crate) fn places_made(design: &Design, roots: &[(usize, ShapeId)]) -> Result<Made, Counted> {
    let needs =
        |c: &Connector| c.kind == ConnectorKind::Glued || crate::fitted::of(c).next().is_some();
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
    let shape_of = |side: &Side| {
        let interface = design.interfaces.get(side.interface);
        interface.map(|i| i.face.shape)
    };
    let mut written: Pairs<usize> = Pairs::new();
    let mut statements: Vec<Statement> = Vec::new();
    let mut bodies: Vec<[ShapeId; 2]> = Vec::new();
    for (of, sides) in connectors.chain(springs) {
        let [Some(a), Some(b)] = [shape_of(&sides[0]), shape_of(&sides[1])] else {
            continue;
        };
        let ends = [End::new(a, &sides[0].frame), End::new(b, &sides[1].frame)];
        let number = statements.len();
        let alike = *written.entry(ends, || number);
        bodies.push([a, b].map(|s| crate::history::strip_rigid_transforms(design, s)));
        statements.push(Statement {
            of,
            sides,
            items: installs(design, of),
            alike,
        });
    }
    let mut made = Made::default();
    if statements.is_empty() {
        return Ok(made);
    }
    // Per shape the sides (number of the statement, side) that it provides.
    let mut provides: BTreeMap<ShapeId, Vec<(usize, usize)>> = BTreeMap::new();
    for (c, statement) in statements.iter().enumerate() {
        for (s, side) in statement.sides.iter().enumerate() {
            let own = design.interfaces.get(side.interface);
            let own = own.map(|i| i.face.shape);
            // (Not every deliverable has it there.)
            let elsewhere = design.on_parts.get(&side.interface);
            let elsewhere = elsewhere.and_then(|on| Some(on.else_on?.0));
            for shape in own.into_iter().chain(elsewhere) {
                provides.entry(shape).or_default().push((c, s));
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
    let springs = statements
        .iter()
        .any(|s| matches!(s.of, Counted::SpringSite(_)));
    let mut seen = BTreeSet::new();
    for &(emit, root) in roots.iter().filter(|r| seen.insert(r.1)) {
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
        let mut found: Vec<[Frames; 2]> = statements
            .iter()
            .map(|statement| {
                let spin_free = matches!(statement.of, Counted::SpringSite(_));
                [(); 2].map(|()| Frames {
                    spin_free,
                    ..Frames::default()
                })
            })
            .collect();
        let mut records = 0;
        let mut record = |found: &mut Vec<[Frames; 2]>, id: ShapeId, at: &Transform| {
            for &(c, s) in provides.get(&id).into_iter().flatten() {
                if records > MAX_RECORDS {
                    break;
                }
                let interface = statements[c].sides[s].interface;
                let is_here = graph.shape_of(design, interface) == id;
                let frame = graph.frame_of(design, interface).filter(|_| is_here);
                let Some(frame) = frame else {
                    continue;
                };
                let before = found[c][s].len;
                found[c][s].add(at.compose(&frame));
                records += found[c][s].len - before;
            }
            records <= MAX_RECORDS
        };
        let mut budget = MAX_STEPS;
        let mut whole = true;
        let machine = Machine::new(design, &graph);
        // What the list has is walked, and what is bought beside its own parts. A shape that is at one
        // place many times is walked there once.
        let mut seen = BTreeSet::new();
        let listed = machine.bodies.iter().map(|b| (b.member, b.shape, b.at));
        let beside = machine.groups.iter().flat_map(|group| {
            let layout = &machine.layouts[group.layout];
            let unlisted = layout.unlisted.iter();
            unlisted.map(|(shape, at)| (group.whole.member, *shape, group.whole.at.compose(at)))
        });
        for (member, shape, at) in listed.chain(beside) {
            let start = Material {
                design,
                at: Some(poses[member].compose(&at)),
            };
            whole &= walk_more(design, shape, start, &mut budget, &mut seen, |id, m| {
                let Some(at) = m.at else {
                    return false;
                };
                whole &= record(&mut found, id, &at);
                whole && below.get(id.0) == Some(&true)
            });
            if !whole {
                break;
            }
        }
        // A group that was taken apart can have an interface as a whole.
        for &group in &graph.groups {
            whole &= record(&mut found, group, &Transform::IDENTITY);
        }
        // (Of all shapes of a group, only these can have one.)
        let with_one = |layout: &Layout| {
            let shapes = layout.shapes.iter();
            let with_one = shapes.filter(|(shape, _)| provides.contains_key(shape));
            with_one.copied().collect::<Vec<_>>()
        };
        let layouts: Vec<_> = machine.layouts.iter().map(with_one).collect();
        for group in &machine.groups {
            for (shape, at) in &layouts[group.layout] {
                let at = poses[group.whole.member].compose(&group.whole.at.compose(at));
                whole &= record(&mut found, *shape, &at);
            }
        }
        if !whole {
            let most = |c: &usize| found[*c][0].len.max(found[*c][1].len);
            let worst = (0..statements.len()).max_by_key(most).unwrap_or(0);
            return Err(statements[worst].of);
        }
        let bindings = springs.then(|| SpringBindings::new(design, &graph));
        let mut places: Pairs<Vec<usize>> = Pairs::new();
        for (number, (statement, [a, b])) in statements.iter().zip(&found).enumerate() {
            let interface = statement.sides[0].interface;
            let joint = match statement.of {
                Counted::Connector(ci) => {
                    // What the assembly itself joins is a place.
                    let edges = graph.edges.iter().filter(|e| e.connector == ci);
                    let own = edges.filter_map(|edge| {
                        let part = graph.parts.get(edge.a)?;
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
            let copies = a.iter().filter(|f| b.contains(&f.compose(&joint.twist)));
            let [first, second] = bodies[number];
            for frame in joint.own.iter().chain(copies) {
                let other = frame.compose(&joint.twist);
                let ends = [End::new(first, frame), End::new(second, &other)];
                let reaching = places.entry(ends, Vec::new);
                if reaching.last() != Some(&number) {
                    reaching.push(number);
                }
            }
        }
        count(&statements, &places, emit, &mut made);
    }
    Ok(made)
}
