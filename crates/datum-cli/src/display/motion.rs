//! Moving the parts of a scene by hand: the answers to the questions of
//! [`datum_view_proto::moving`].
//!
//! ```text
//!  design.json ─► compile again ─► the same source and the same bodies? ─► one Drag per assembly
//!                                  (as for the mounting order)              │  ranges from the
//!                                                                           ▼  drawn pose
//!  Pull, Move, OtherWay ─► node to member ─► datum_core::drag ─► member to nodes ─► Stand
//!  Settle ─► the numbers ─► compile with them ─► where that build has everything ─► Settled
//! ```
//!
//! What is kept here is of the build alone. Every question brings the pose it starts from, so an
//! answer nobody waited for leaves nothing behind. `datum_core::drag` does the moving; this file
//! says which node is which member and which row is which joint.

use std::collections::BTreeMap;
use std::path::Path;

use datum_core::assembly::Transform;
use datum_core::drag::{self, Drag, End, Grab, Mobility, Moved, Numbers, Refused};
use datum_core::ir::ShapeId;
use datum_core::joints::{JointName, JointReport, JointValue, SetBy};
use datum_core::mechanism::joint_values;
use datum_core::mounting_pose::Deliverable;
use datum_core::Span;
use datum_view_proto::{
    self as proto, Answer, Coordinates, Diagnostic, Joint, JointPin, Limit, Machine, MachineRow,
    Movable, MoveRow, Moves, PartMoves, Pose, Pull, Query, QueryError, RowOf, Settle, Settled,
    Sight, Stand, StandEnd,
};

use super::build::{compile_for_viewer, Compiled};
use super::mounting::{
    compiled_again, internal, read, same_bodies, unchanged_since, Assembled, Made, Members,
};
use super::protocol::{DESIGN_FILE, MEMBERS_FILE, SOURCES_FILE};
use super::source::Places;
use crate::sources::Sources;

/// Between two poses on the way to another way to stand no joint goes further than this, mm or
/// rad: the page draws straight lines between them.
const WAY_STEP: [f64; 2] = [5.0, 0.1];
/// And there are no more of them.
const WAY_STEPS: f64 = 40.0;

/// What can be moved in the build of one folder.
pub(super) struct Motion {
    made: Made,
    known: Members,
    sources: Sources,
    /// One for each of [`Members::assemblies`].
    machines: Vec<Mechanism>,
    movable: Movable,
}

/// One assembly of the scene.
struct Mechanism {
    /// Its group.
    node: u32,
    /// `None`: nothing in it moves.
    drag: Option<Drag>,
    /// By member of the connector graph, the nodes that go with it: its own and its hardware's.
    nodes: Vec<Vec<u32>>,
    /// By row, as the answers name it.
    rows: Vec<Shown>,
    /// The joints of the emitted assemblies by number, with their names.
    joints: BTreeMap<usize, JointName>,
    limits: BTreeMap<usize, Limit>,
}

/// The row of a joint: what is written for a value of it.
struct Shown {
    of: RowOf,
    unit: &'static str,
    /// The source has a formula for it.
    formula: bool,
}

impl Motion {
    /// The build in `dir`, compiled once more.
    pub fn open(dir: &Path) -> Result<Motion, QueryError> {
        let made: Made = read(dir, DESIGN_FILE)?;
        let known: Members = read(dir, MEMBERS_FILE)?;
        let sources: Sources = read(dir, SOURCES_FILE)?;
        Motion::of(made, known, sources)
    }

    fn of(mut made: Made, known: Members, sources: Sources) -> Result<Motion, QueryError> {
        // Also without a value it has to say what its joints are.
        made.args.joints.get_or_insert_default();
        let (compiled, mut read) = compiled_again(&made, &sources)?;
        let mut machines = Vec::new();
        let mut movable = Movable::default();
        for assembled in &known.assemblies {
            let (mechanism, machine) = mechanism(&made, &compiled, assembled)?;
            machines.push(mechanism);
            movable.machines.push(machine);
        }
        unchanged_since(&mut read)?;
        Ok(Motion {
            made,
            known,
            sources,
            machines,
            movable,
        })
    }

    pub fn answer(&self, query: &Query) -> Result<Answer, QueryError> {
        match query {
            Query::Movable => Ok(Answer::Movable(self.movable.clone())),
            Query::Pull(pull) => self.pull(pull).map(Answer::Stand),
            Query::OtherWay(pull) => self.other_way(pull).map(|way| Answer::OtherWay { way }),
            Query::Move(to) => self.move_row(to).map(Answer::Stand),
            Query::Settle(settle) => self.settle(settle).map(Answer::Settled),
            _ => Err(internal("this process only moves parts".to_string())),
        }
    }

    fn pull(&self, pull: &Pull) -> Result<Stand, QueryError> {
        let (machine, drag, grab, sight) = self.held(pull)?;
        let moved = drag.pull(&pull.from, &grab, &sight).map_err(refused)?;
        Ok(machine.stand(drag, &moved))
    }

    fn other_way(&self, pull: &Pull) -> Result<Vec<Stand>, QueryError> {
        let (machine, drag, grab, sight) = self.held(pull)?;
        let other = drag.other_way(&pull.from, &grab, &sight);
        let Some(there) = other.map_err(refused)? else {
            return Ok(Vec::new());
        };
        let to = &there.pose.coordinates;
        let ways = pull
            .from
            .iter()
            .zip(to)
            .enumerate()
            .flat_map(|(j, (a, b))| {
                let most = WAY_STEP[usize::from(machine.is_turn(j))];
                a.iter().zip(b).map(move |(a, b)| (b - a).abs() / most)
            });
        let steps = ways.fold(1.0, f64::max).ceil().min(WAY_STEPS) as u32;
        let stands = (1..steps).map(|i| {
            let part = f64::from(i) / f64::from(steps);
            let pose = drag.glide(&pull.from, to, part).map_err(refused)?;
            let on_the_way = Moved {
                pose,
                left: there.left,
                end: End::Underway,
            };
            Ok(machine.stand(drag, &on_the_way))
        });
        let mut way = stands.collect::<Result<Vec<_>, QueryError>>()?;
        way.push(machine.stand(drag, &there));
        Ok(way)
    }

    fn move_row(&self, to: &MoveRow) -> Result<Stand, QueryError> {
        let (machine, drag) = self.machine(to.assembly)?;
        let row = to.row as usize;
        let joint = drag.rows().get(row).ok_or_else(|| gone("row"))?.joint;
        // Past its end it goes to the end, and says so.
        let value = drag.coordinate(joint, to.value);
        let mut moved = drag.set(&to.from, row, value).map_err(refused)?;
        let away = moved.pose.coordinates.get(joint).and_then(|c| c.first());
        moved.left = away.map_or(moved.left, |at| (drag.shown(joint, *at) - to.value).abs());
        Ok(machine.stand(drag, &moved))
    }

    fn settle(&self, settle: &Settle) -> Result<Settled, QueryError> {
        let (machine, drag) = self.machine(settle.assembly)?;
        let Some(numbers) = drag.let_go(&settle.at).map_err(refused)? else {
            let why = "no rounded numbers give this pose: the loops of the linkage do not close, \
                       or a joint leaves its range";
            return Ok(Settled::Refused {
                diagnostics: vec![said(why)],
            });
        };
        if numbers.rows.is_empty() {
            return Ok(Settled::Unchanged);
        }
        let mut pins = BTreeMap::new();
        let mut joints = BTreeMap::new();
        let mut args = self.made.args.clone();
        let follows = self.follows(machine, drag, &numbers)?;
        let tried = args.joints.get_or_insert_default();
        for &(row, value) in &numbers.rows {
            let (Some(shown), Some(of)) = (machine.rows.get(row), drag.rows().get(row)) else {
                return Err(gone("row"));
            };
            if follows.contains(&row) {
                continue;
            }
            let text = format!("{value}{}", shown.unit);
            match &shown.of {
                RowOf::Parameter { name } => {
                    set(&mut args.sets, name, &text);
                    pins.insert(name.clone(), text);
                }
                RowOf::Joint { name } => {
                    let known = machine.joints.get(&of.joint).ok_or_else(|| gone("joint"))?;
                    let position = JointValue::typed(&text, shown.unit).map_err(internal)?;
                    tried.0.insert(known.clone(), position);
                    joints.insert(name.clone(), JointPin::Position(text));
                }
            }
        }
        for joint in &numbers.released {
            let known = machine.joints.get(joint).ok_or_else(|| gone("joint"))?;
            tried.0.insert(known.clone(), JointValue::Released);
            joints.insert(known.to_string(), JointPin::Released);
        }
        let stands = Moved {
            pose: numbers.pose,
            left: 0.0,
            end: End::Reached,
        };
        let mut stands = stands;
        // As the build does it: formulas, spring forces and checks are not in the drag.
        let compiled = compile_for_viewer(&self.made.design, &args);
        if !(compiled.sources(&self.made.design, args.wrapper.as_deref())).same_as(&self.sources) {
            return Err(QueryError::SourceChanged);
        }
        let Some((design, _)) = compiled.emitted() else {
            return Ok(Settled::Refused {
                diagnostics: compiled.errors(&self.made.design),
            });
        };
        let assembled = (self.known.assemblies.iter()).find(|a| a.node == settle.assembly);
        if let Some(assembled) = assembled {
            let built = Deliverable::new(design, Some(ShapeId(assembled.shape)));
            // A number can change which parts there are, or where a joint is on them. Then only the
            // build can show it, and until it is there the parts stand where they were let go.
            if let Some(pose) = as_built(assembled, drag, &built) {
                stands.pose = pose;
            }
        }
        Ok(Settled::Numbers {
            pins,
            joints,
            stands: Box::new(machine.stand(drag, &stands)),
            other_side: numbers.other_side,
        })
    }

    /// The rows of formulas that come to these numbers by themselves, once the others have theirs.
    /// They have moved because an earlier [`Settle`] of this build has moved them, and nobody has
    /// put a value in the place of the formula.
    fn follows(
        &self,
        machine: &Mechanism,
        drag: &Drag,
        numbers: &Numbers,
    ) -> Result<Vec<usize>, QueryError> {
        let mut args = self.made.args.clone();
        let tried = args.joints.get_or_insert_default();
        let mut formulas = Vec::new();
        for &(row, value) in &numbers.rows {
            let (Some(shown), Some(of)) = (machine.rows.get(row), drag.rows().get(row)) else {
                return Err(gone("row"));
            };
            let text = format!("{value}{}", shown.unit);
            match (&shown.of, machine.joints.get(&of.joint)) {
                (RowOf::Parameter { name }, _) => set(&mut args.sets, name, &text),
                (_, Some(name)) if shown.formula && !tried.0.contains_key(name) => {
                    formulas.push((row, of.joint, value));
                }
                (_, Some(name)) => {
                    let position = JointValue::typed(&text, shown.unit).map_err(internal)?;
                    tried.0.insert(name.clone(), position);
                }
                (_, None) => return Err(gone("joint")),
            }
        }
        if formulas.is_empty() {
            return Ok(Vec::new());
        }
        let compiled = compile_for_viewer(&self.made.design, &args);
        let assembled = (self.known.assemblies.iter()).find(|a| a.node == machine.node);
        let (Some((design, _)), Some(assembled)) = (compiled.emitted(), assembled) else {
            return Ok(Vec::new());
        };
        let built = Deliverable::new(design, Some(ShapeId(assembled.shape)));
        let Some(pose) = as_built(assembled, drag, &built) else {
            return Ok(Vec::new());
        };
        let same = |&(row, joint, value): &(usize, usize, f64)| {
            let at = *pose.coordinates.get(joint)?.first()?;
            // As the numbers are rounded.
            let fine = if machine.is_turn(joint) { 0.01 } else { 0.001 };
            ((drag.shown(joint, at) - value).abs() <= fine).then_some(row)
        };
        Ok(formulas.iter().filter_map(same).collect())
    }

    fn machine(&self, assembly: u32) -> Result<(&Mechanism, &Drag), QueryError> {
        let machine = self.machines.iter().find(|m| m.node == assembly);
        let machine = machine.ok_or_else(|| gone("assembly"))?;
        let nothing = || QueryError::Kernel {
            why: "nothing in this assembly can be moved".to_string(),
        };
        Ok((machine, machine.drag.as_ref().ok_or_else(nothing)?))
    }

    /// What is held, and where: in the member's own coordinates.
    fn held(&self, pull: &Pull) -> Result<(&Mechanism, &Drag, Grab, drag::Sight), QueryError> {
        let has = |m: &Mechanism| m.nodes.iter().position(|nodes| nodes.contains(&pull.node));
        let found = self.machines.iter().find_map(|m| Some((m.node, has(m)?)));
        let (assembly, member) = found.ok_or_else(|| gone("part"))?;
        let (machine, drag) = self.machine(assembly)?;
        let home = drag.home().members.get(member).copied().flatten();
        let home = home
            .as_ref()
            .and_then(pose_of)
            .ok_or_else(|| gone("part"))?;
        let grab = Grab {
            member,
            point: home.inverse().point(pull.point),
        };
        let Sight {
            from,
            direction,
            pixel,
        } = pull.sight;
        let sight = drag::Sight {
            from,
            direction,
            pixel,
        };
        Ok((machine, drag, grab, sight))
    }
}

impl Mechanism {
    fn is_turn(&self, joint: usize) -> bool {
        self.limits.get(&joint).is_some_and(|l| l.unit == "deg")
    }

    fn stand(&self, drag: &Drag, moved: &Moved) -> Stand {
        let at: Coordinates = moved.pose.coordinates.clone();
        let value = |joint: usize| {
            let at = at.get(joint).and_then(|c| c.first()).copied();
            drag.shown(joint, at.unwrap_or_default())
        };
        let end = match &moved.end {
            End::Reached => StandEnd::Reached,
            End::Underway => StandEnd::Underway,
            End::Stopped { by } => StandEnd::Stopped {
                by: (by.iter())
                    .filter_map(|joint| {
                        let limit = self.limits.get(joint)?.clone();
                        let (low, high) = drag.range(*joint)?;
                        let [low, high] = [low, high].map(|end| drag.shown(*joint, end));
                        let at = value(*joint);
                        let value = if (at - low).abs() < (at - high).abs() {
                            low
                        } else {
                            high
                        };
                        Some(Limit { value, ..limit })
                    })
                    .collect(),
            },
        };
        Stand {
            moved: self.moved(drag, &moved.pose.members),
            values: drag.rows().iter().map(|row| value(row.joint)).collect(),
            left: moved.left,
            end,
            at,
        }
    }

    /// Where the nodes are when the members stand `there`, seen from their places in the scene.
    fn moved(&self, drag: &Drag, there: &[Option<Transform>]) -> Vec<proto::Moved> {
        let mut out = Vec::new();
        for ((nodes, home), there) in (self.nodes.iter()).zip(&drag.home().members).zip(there) {
            let poses = home
                .as_ref()
                .and_then(pose_of)
                .zip(there.as_ref().and_then(pose_of));
            let Some((home, there)) = poses else {
                continue;
            };
            let pose = home.inverse().then(&there);
            if !pose.is_still() {
                out.extend(nodes.iter().map(|&node| proto::Moved { node, pose }));
            }
        }
        out.sort_by_key(|m| m.node);
        out
    }
}

/// How far two poses may be apart and still count as one, mm.
const SAME_PLACE: f64 = 1e-3;

/// Where another build of the design has everything, as a pose a drag can go on from. `None` when it
/// is no such pose, because its parts or its joints are not the same.
fn as_built(assembled: &Assembled, drag: &Drag, built: &Deliverable<'_>) -> Option<drag::Pose> {
    same_bodies(assembled, built).ok()?;
    let read = joint_values(&built.design, &built.graph, &built.solved);
    let home = &drag.home().coordinates;
    let read = read.into_iter().zip(home);
    let coordinates = read.map(|(q, home)| q.unwrap_or_else(|| home.clone()));
    let pose = drag.pose_of(&coordinates.collect()).ok()?;
    let near = |(a, b): (&Option<Transform>, &Option<Transform>)| match (a, b) {
        (Some(a), Some(b)) => a.trans.iter().zip(b.trans).all(|(a, b)| (a - b).abs() <= SAME_PLACE),
        (a, b) => a.is_none() == b.is_none(),
    };
    let mut places = pose.members.iter().zip(&built.solved.placements);
    places.all(near).then_some(pose)
}

/// What moves in one assembly, and what the page is told about it.
fn mechanism(
    made: &Made,
    compiled: &Compiled,
    assembled: &Assembled,
) -> Result<(Mechanism, Machine), QueryError> {
    let no_more = || internal("the design compiles no more".to_string());
    let (design, _) = compiled.emitted().ok_or_else(no_more)?;
    let report = compiled.joints().ok_or_else(no_more)?;
    let root = Some(ShapeId(assembled.shape));
    let emitted = Deliverable::new(design, root);
    same_bodies(assembled, &emitted)?;
    let mut drag = Drag::new(&emitted.design, &emitted.graph, &report.sources);
    let mut drawn_ranges = Vec::new();
    if let Some(drag) = &mut drag {
        let before: Vec<_> = (drag.rows().iter()).map(|r| drag.range(r.joint)).collect();
        widen(drag, made, assembled, report);
        let rows = drag.rows().iter().zip(before);
        drawn_ranges.extend(rows.map(|(r, before)| drag.range(r.joint) != before));
    }
    let mut places = compiled.places(&made.design);
    let nodes = nodes(assembled, &emitted);
    let mut mechanism = Mechanism {
        node: assembled.node,
        drag: None,
        nodes,
        rows: Vec::new(),
        joints: (report.names.iter())
            .map(|(name, j)| (*j, name.clone()))
            .collect(),
        limits: BTreeMap::new(),
    };
    let mut machine = Machine {
        assembly: assembled.node,
        ..Machine::default()
    };
    let fixed = [Mobility::Fixed];
    if let Some(drag) = &drag {
        let of_this = |joint: usize| {
            let mut edges = emitted.graph.edges.iter();
            edges.any(|e| {
                let connector = emitted.design.connectors.get(e.connector);
                connector.and_then(|c| c.kind.mech_joint()) == Some(joint)
            })
        };
        for (name, joint) in report.names.iter().filter(|(_, j)| of_this(*j)) {
            let (Some(source), Some(kind)) =
                (report.sources.get(*joint), design.mech_joints.get(*joint))
            else {
                continue;
            };
            let unit = if kind.kind.is_angular() { "deg" } else { "mm" };
            let at = |span: Option<Span>, places: &mut Places<'_>| span.and_then(|s| places.at(s));
            let told = Joint {
                name: name.to_string(),
                assembly: name.assembly.clone(),
                copy: name.copy,
                copies: name.copies,
                members: name.members.clone(),
                number: name.number,
                source: at(Some(source.joint), &mut places),
                position: at(source.position, &mut places),
                own: source.own.map(|own| drag.shown(*joint, own)),
                formula: match &source.set_by {
                    SetBy::Formula { text, .. } => Some(text.clone()),
                    _ => None,
                },
                unit: unit.to_string(),
                unranged: kind.range.is_none(),
            };
            let row = drag.rows().iter().position(|r| r.joints.contains(joint));
            let parameter = row.and_then(|r| drag.rows()[r].parameter.clone());
            mechanism.limits.insert(
                *joint,
                Limit {
                    row: row.map(|r| r as u32),
                    name: parameter.unwrap_or_else(|| told.name.clone()),
                    value: 0.0,
                    unit: unit.to_string(),
                    source: told.source.clone(),
                },
            );
            machine.joints.push(told);
        }
        for (row, drawn) in drag.rows().iter().zip(drawn_ranges) {
            let limit = mechanism.limits.get(&row.joint);
            let limit = limit.ok_or_else(|| internal("a row has no joint".to_string()))?;
            let of = match &row.parameter {
                Some(name) => RowOf::Parameter { name: name.clone() },
                None => RowOf::Joint {
                    name: limit.name.clone(),
                },
            };
            let at = drag
                .home()
                .coordinates
                .get(row.joint)
                .and_then(|c| c.first());
            let range = drag.range(row.joint);
            machine.rows.push(MachineRow {
                of: of.clone(),
                unit: limit.unit.clone(),
                value: drag.shown(row.joint, at.copied().unwrap_or_default()),
                range: range.map(|(a, b)| [a, b].map(|end| drag.shown(row.joint, end))),
                drawn,
                source: limit.source.clone(),
            });
            let set_by = report.sources.get(row.joint).map(|s| &s.set_by);
            mechanism.rows.push(Shown {
                of,
                formula: matches!(set_by, Some(SetBy::Formula { .. })),
                unit: if limit.unit == "deg" { "deg" } else { "mm" },
            });
        }
        machine.home = drag.home().coordinates.clone();
    }
    let does = drag.as_ref().map_or(&fixed[..], |drag| drag.mobility());
    for (member, nodes) in mechanism.nodes.iter().enumerate() {
        let moves = match does.get(member) {
            Some(Mobility::Moves(rows)) => Moves::With {
                rows: rows.iter().map(|r| *r as u32).collect(),
            },
            Some(Mobility::SetDown) => Moves::SetDown,
            Some(Mobility::Fixed) | None => Moves::Fixed,
        };
        let parts = nodes.iter().map(|&node| PartMoves {
            node,
            moves: moves.clone(),
        });
        machine.parts.extend(parts);
    }
    machine.parts.sort_by_key(|p| p.node);
    let ranged = machine.rows.iter().filter(|r| r.drawn).count();
    eprintln!(
        "{}: {} joints, {} rows, {ranged} with the range of the drawn pose",
        assembled.names.first().map_or("?", String::as_str),
        machine.joints.len(),
        machine.rows.len(),
    );
    mechanism.drag = drag;
    Ok((mechanism, machine))
}

/// Take the ranges of the design as it is drawn, where they are those of the same machine
/// ([`Drag::widen`]).
fn widen(drag: &mut Drag, made: &Made, assembled: &Assembled, report: &JointReport) {
    let mut drawn: BTreeMap<usize, (String, String)> = BTreeMap::new();
    for row in drag.rows() {
        for &joint in &row.joints {
            let turns = drag.shown(joint, 1.0) != drag.shown(joint, 0.0) + 1.0;
            let unit = if turns { "deg" } else { "mm" };
            if let Some(SetBy::Parameter { key, .. }) = report.sources.get(joint).map(|s| &s.set_by)
            {
                let home = format!("{}{unit}", drag.shown(joint, 0.0));
                drawn.insert(joint, (key.clone(), home));
            }
        }
    }
    drag.widen(|joints| {
        let mut args = made.args.clone();
        for (key, home) in joints.iter().filter_map(|j| drawn.get(j)) {
            set(&mut args.sets, key, home);
        }
        let compiled = compile_for_viewer(&made.design, &args);
        let Some((design, _)) = compiled.emitted() else {
            eprintln!("as drawn (joints {joints:?}) the design does not compile");
            return None;
        };
        let there = Deliverable::new(design, Some(ShapeId(assembled.shape)));
        same_bodies(assembled, &there).ok()?;
        Some((there.design.into_owned(), there.graph))
    });
}

/// By member, the nodes that stand where it does: bolts, washers and nuts go with the first part
/// of their connector.
fn nodes(assembled: &Assembled, here: &Deliverable<'_>) -> Vec<Vec<u32>> {
    let placed = &assembled.placed;
    let mut nodes: Vec<Vec<u32>> = (placed.members.iter())
        .map(|node| node.iter().copied().collect())
        .collect();
    let edges = &here.graph.edges;
    let fasteners = (placed.fasteners.iter()).map(|f| (f.node, edges.get(f.edge)));
    let nuts =
        (placed.nuts.iter()).map(|n| (n.node, edges.iter().find(|e| e.connector == n.connector)));
    for (node, edge) in fasteners.chain(nuts) {
        if let Some(with) = edge.and_then(|e| nodes.get_mut(e.a)) {
            with.push(node);
        }
    }
    nodes
}

/// `value` for the parameter `name`, in place of another one.
fn set(sets: &mut Vec<String>, name: &str, value: &str) {
    sets.retain(|set| set.split_once('=').is_none_or(|(known, _)| known != name));
    sets.push(format!("{name}={value}"));
}

/// `None` for one that is not rigid.
fn pose_of(t: &Transform) -> Option<Pose> {
    super::mounting::pose(t)
}

fn gone(what: &str) -> QueryError {
    internal(format!("the build has no such {what} that can be moved"))
}

fn refused(why: Refused) -> QueryError {
    QueryError::Kernel {
        why: match why {
            Refused::NoPose => "these are not the coordinates of a pose of this build",
            Refused::NoGoal => "there is no such part or row, or a number is none",
        }
        .to_string(),
    }
}

fn said(why: &str) -> Diagnostic {
    Diagnostic {
        code: None,
        error: true,
        message: why.to_string(),
        source: None,
        rendered: format!("error: {why}"),
    }
}

#[cfg(test)]
mod tests {
    use super::super::build::{construct, BuildArgs, Outcome};
    use super::*;
    use datum_view_proto::{BBox, Scene};

    /// A yoke on a post, whose range the source narrows once it is lifted; a motor at the end of its
    /// own range, which excludes the drawn pose; an arm on a pivot that no parameter sets.
    const LIFT: &str = r#"
struct Seat { d: Length }
fn body(n: Count) -> Solid { return box(10mm + 1mm * n, 10mm, 4mm); }
fn up(x: Length, z: Length) -> Solid { return move(cylinder(6mm, 4mm, datum_z()), x, 0mm, z); }
fn along(y: Length) -> Solid { return move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 1, 0, 90deg), 0mm, y, 0mm); }
fn pin() -> Seat { return Seat { d: 6mm }; }
fn bore() -> Seat { return Seat { d: 6.6mm }; }
fn machine(hub: Length, du: Length = 10mm) -> Part {
    let base = body(1); base.name = "base";
    let yoke = move(body(2), 0mm, 0mm, 20mm); yoke.name = "yoke";
    let guide = provide(base.guide, pin(), up(0mm, 20mm));
    let bush = provide(yoke.bush, bore(), up(0mm, 20mm));
    if hub == 0mm { slide(guide, bush, 0mm, 9mm, hub); } else { slide(guide, bush, hub - 0.001mm, hub, hub); }
    let motor = move(body(3), 0mm, -40mm, 0mm); motor.name = "motor";
    rail(provide(base.groove, pin(), along(-40mm)), provide(motor.tenon, bore(), along(-40mm)), 9.9mm, 10mm, du);
    let arm = move(body(4), 40mm, 0mm, 0mm); arm.name = "arm";
    pivot(provide(base.axis, pin(), up(40mm, 0mm)), provide(arm.eye, bore(), up(40mm, 0mm)), -90deg, 90deg, 10deg);
    return assembly(base, yoke, motor, arm);
}
fn main() { process fdm; emit machine(4.5mm); }
"#;

    struct Left {
        _dir: tempfile::TempDir,
        made: Made,
        scene: Scene,
        known: Members,
        sources: Sources,
    }

    fn built(args: BuildArgs) -> Left {
        let dir = tempfile::tempdir().unwrap();
        // Its own project file, so one further up is not looked for.
        std::fs::write(dir.path().join("datum.toml"), "").unwrap();
        let design = dir.path().join("lift.datum");
        std::fs::write(&design, LIFT).unwrap();
        let compiled = compile_for_viewer(&design, &args);
        let sources = compiled.sources(&design, None);
        let built = match construct(&design, &args, &compiled, None) {
            Outcome::Built(built) => *built,
            Outcome::Rejected(why) => panic!("{why:?}"),
        };
        Left {
            known: Members::of(&built.scene, built.assembled),
            scene: built.scene,
            made: Made { design, args },
            sources,
            _dir: dir,
        }
    }

    impl Left {
        fn motion(&self) -> Result<Motion, QueryError> {
            Motion::of(self.made.clone(), self.known.clone(), self.sources.clone())
        }

        fn node(&self, name: &str) -> u32 {
            let nodes = &self.known.assemblies[0];
            let member = nodes.names.iter().position(|n| n == name).unwrap();
            nodes.placed.members[member].unwrap()
        }

        fn bbox(&self, name: &str) -> BBox {
            self.scene.nodes[self.node(name) as usize].bbox.unwrap()
        }
    }

    fn row<'a>(machine: &'a Machine, name: &str) -> (u32, &'a MachineRow) {
        let named = |r: &MachineRow| match &r.of {
            RowOf::Parameter { name: n } | RowOf::Joint { name: n } => n.contains(name),
        };
        let at = machine.rows.iter().position(named).unwrap();
        (at as u32, &machine.rows[at])
    }

    // Value: protects=after a release the yoke still moves over its whole lift, a motor whose range
    // excludes the drawn pose keeps the range on screen, and a build with the numbers of Settle puts
    // every part where Settle said; fails_when=the ranges come from the build on screen, a node is
    // taken for another member, or a number does not reach the build.
    #[test]
    fn a_drag_ends_where_a_build_with_its_numbers_has_the_parts() {
        let before = built(BuildArgs::default());
        let motion = before.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let (hub, lift) = row(machine, "hub");
        assert_eq!((lift.range, lift.drawn), (Some([0.0, 9.0]), true));
        let (_, motor) = row(machine, "du");
        assert_eq!((motor.range, motor.drawn), (Some([9.9, 10.0]), false));
        let (turn, arm) = row(machine, "`arm`");
        assert_eq!((arm.unit.as_str(), arm.value), ("deg", 10.0));
        let base = machine.parts.iter().find(|p| p.node == before.node("base"));
        assert_eq!(base.unwrap().moves, Moves::Fixed);

        // The yoke is held at a corner and pulled 2.5 mm up, then the arm turned by its row.
        let held = before.bbox("yoke").max;
        let pull = |from: &Coordinates, z: f64| {
            let query = Query::Pull(Pull {
                drag: 1,
                node: before.node("yoke"),
                point: held,
                from: from.clone(),
                sight: Sight {
                    from: [held[0], -500.0, held[2] + z],
                    direction: [0.0, 1.0, 0.0],
                    pixel: 0.1,
                },
            });
            match motion.answer(&query).unwrap() {
                Answer::Stand(stand) => stand,
                other => panic!("{other:?}"),
            }
        };
        let up = pull(&machine.home, 2.5);
        assert_eq!(up.end, StandEnd::Reached);
        assert!((up.values[hub as usize] - 7.0).abs() < 0.05, "{up:?}");
        let far = pull(&up.at, 30.0);
        let StandEnd::Stopped { by } = &far.end else {
            panic!("{far:?}")
        };
        assert_eq!((by[0].row, by[0].value), (Some(hub), 9.0));
        assert!(by[0].source.is_some());

        let turned = motion.move_row(&MoveRow {
            drag: 2,
            assembly: machine.assembly,
            row: turn,
            value: -37.0,
            from: up.at.clone(),
        });
        let turned = turned.unwrap();
        assert_eq!(turned.end, StandEnd::Reached);
        let settled = motion.settle(&Settle {
            drag: 2,
            assembly: machine.assembly,
            at: turned.at,
        });
        let Settled::Numbers {
            pins,
            joints,
            stands,
            other_side,
        } = settled.unwrap()
        else {
            panic!("numbers")
        };
        assert!(!other_side);
        let (name, value) = pins.first_key_value().unwrap();
        assert!(name.contains("hub") && value.starts_with('7'), "{pins:?}");
        let joint = &machine.joints.iter().find(|j| joints.contains_key(&j.name));
        assert_eq!(joint.unwrap().own.map(f64::round), Some(10.0));
        assert_eq!(
            joints.values().next(),
            Some(&JointPin::Position("-37deg".into()))
        );

        let named = motion.machines[0].joints.values();
        let named = named.filter(|n| joints.contains_key(&n.to_string()));
        let tried = named.map(|n| (n.clone(), JointValue::Position((-37f64).to_radians())));
        let after = built(BuildArgs {
            sets: vec![format!("{name}={value}")],
            joints: Some(tried.collect::<Vec<_>>().into()),
            ..BuildArgs::default()
        });
        for part in ["base", "yoke", "motor", "arm"] {
            let node = before.node(part);
            let pose = stands.moved.iter().find(|m| m.node == node).map(|m| m.pose);
            assert_eq!(pose.is_some(), ["yoke", "arm"].contains(&part), "{part}");
            // (Boxes: the one of a turned box is larger, so its middle counts.)
            let middle = |b: BBox| [0, 1, 2].map(|k| (b.min[k] + b.max[k]) / 2.0);
            let said = pose.unwrap_or_default().point(middle(before.bbox(part)));
            let there = middle(after.bbox(part));
            for k in 0..3 {
                assert!(
                    (said[k] - there[k]).abs() < 1e-3,
                    "{part}: {said:?} {there:?}"
                );
            }
        }

        let still = Settle {
            drag: 3,
            assembly: machine.assembly,
            at: machine.home.clone(),
        };
        assert_eq!(motion.settle(&still).unwrap(), Settled::Unchanged);
    }

    // Value: protects=parts are moved only in the model the page shows; fails_when=a changed source,
    // or other members under the same source, go through, at the start or when somebody lets go.
    #[test]
    fn a_design_that_is_not_the_one_on_screen_is_refused() {
        let mut left = built(BuildArgs::default());
        left.known.assemblies[0].names.swap(1, 2);
        let other = left.motion().err().unwrap();
        assert!(other.to_string().contains("other parts"), "{other}");
        left.known.assemblies[0].names.swap(1, 2);

        let motion = left.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let (hub, _) = row(machine, "hub");
        let moved = motion.move_row(&MoveRow {
            drag: 1,
            assembly: machine.assembly,
            row: hub,
            value: 1.0,
            from: machine.home.clone(),
        });
        std::fs::write(&left.made.design, LIFT.replace("40mm", "41mm")).unwrap();
        let settled = motion.settle(&Settle {
            drag: 1,
            assembly: machine.assembly,
            at: moved.unwrap().at,
        });
        assert_eq!(settled, Err(QueryError::SourceChanged));
        assert_eq!(left.motion().err(), Some(QueryError::SourceChanged));
    }
}
