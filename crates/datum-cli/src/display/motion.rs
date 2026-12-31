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
//! Which shapes cannot be right while parts are away from their places is found in [`shapes`].
//!
//! What is kept here is of the build alone. Every question brings the pose it starts from, so an
//! answer nobody waited for leaves nothing behind. `datum_core::drag` does the moving; this file
//! says which node is which member and which row is which joint.

mod shapes;

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use datum_core::assembly::Transform;
use datum_core::drag::{self, Drag, End, GlideEdge, Grab, Mobility, Moved, Numbers, Refused};
use datum_core::ir::ShapeId;
use datum_core::joints::{JointName, JointReport, JointValue, SetBy};
use datum_core::mechanism::joint_values;
use datum_core::mounting_pose::Deliverable;
use datum_core::Span;
use datum_view_proto::{
    self as proto, Answer, Coordinates, Joint, JointPin, Limit, Machine, MachineRow, Movable,
    MoveRow, Moves, PartMoves, Pose, Pull, Query, QueryError, RowOf, Settle, Settled, Sight, Stand,
    StandEnd,
};

use super::build::{compile_for_viewer, BuildArgs, Compiled};
use super::mounting::{
    compiled_again, internal, read, same_bodies, unchanged_since, Assembled, Made, Members,
};
use super::protocol::{DESIGN_FILE, MEMBERS_FILE, REMARK, SOURCES_FILE};
use super::source::Places;
use crate::serve::spelled;
use crate::sources::Sources;
use shapes::{Search, Shapes};

/// Between two poses on the way to another way to stand no joint goes further than this, mm or
/// rad: the page draws straight lines between them.
const WAY_STEP: [f64; 2] = [5.0, 0.1];
/// And there are no more of them: through a closed loop each pose takes about 10 ms, and the whole
/// answer has to stay far below the time a step may take.
const WAY_STEPS: f64 = 24.0;

/// Nearer than this a row is at the number it was set to: the steps of a drag end there.
const THERE: f64 = 1e-6;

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
    /// One for each of [`Machine::glide`].
    glide: Vec<GlideEdge>,
    /// `None`: nothing in it moves.
    shapes: Option<Shapes>,
}

/// The row of a joint: what is written for a value of it.
struct Shown {
    of: RowOf,
    unit: &'static str,
    /// The source has a formula for it.
    formula: bool,
}

/// What the page is told of a pose that was let go, by name: [`Settled::Numbers`].
#[derive(Default)]
struct Told {
    pins: BTreeMap<String, Option<String>>,
    joints: BTreeMap<String, Option<JointPin>>,
    still: BTreeMap<String, Option<JointPin>>,
    /// The rows that get back what they were built with.
    back: Vec<usize>,
}

impl Told {
    fn is_nothing(&self) -> bool {
        self.pins.is_empty() && self.joints.is_empty() && self.still.is_empty()
    }
}

impl Motion {
    /// The build in `dir`, compiled once more.
    pub fn open(dir: &Path) -> Result<Motion, QueryError> {
        let made: Made = read(dir, DESIGN_FILE)?;
        let known: Members = read(dir, MEMBERS_FILE)?;
        let sources: Sources = read(dir, SOURCES_FILE)?;
        let motion = Motion::of(made, known, sources)?;
        let searches = motion.searches();
        // Nobody waits for it, and it ends with the process.
        std::thread::spawn(move || searches.iter().for_each(Search::run));
        Ok(motion)
    }

    /// What is still to be found out about the shapes.
    fn searches(&self) -> Vec<Search> {
        let machines = self.machines.iter();
        let of = |m: &Mechanism| {
            let (shapes, drag) = (m.shapes.as_ref()?, m.drag.as_ref()?);
            shapes.search(&self.made, &self.sources, drag)
        };
        machines.filter_map(of).collect()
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
        let away = drag::coordinate(&moved.pose.coordinates, joint);
        moved.left = away.map_or(moved.left, |at| (drag.shown(joint, at) - to.value).abs());
        Ok(machine.stand(drag, &moved))
    }

    /// What this drag has moved gets the numbers of the pose, or back what it was built with where
    /// it stands there again. All else stays as the server has it: what the drags before have set is
    /// in the pose, but not in the answer.
    fn settle(&self, settle: &Settle) -> Result<Settled, QueryError> {
        let (machine, drag) = self.machine(settle.assembly)?;
        let hand = drag.moved_between(&settle.from, &settle.at);
        if hand.map_err(refused)?.is_empty() {
            return Ok(Settled::Unchanged);
        }
        let mut exact = machine.exact(drag, settle)?;
        let mut strayed = BTreeSet::new();
        loop {
            let Some(numbers) = drag.let_go(&settle.at, &exact).map_err(refused)? else {
                // Read again, for the lines: only a refusal says where in the source it stands.
                let compiled = compile_for_viewer(&self.made.design, &self.made.args);
                let wrapper = self.made.args.wrapper.as_deref();
                if !(compiled.sources(&self.made.design, wrapper)).same_as(&self.sources) {
                    return Err(QueryError::SourceChanged);
                }
                let why = drag.no_numbers(&settle.at);
                let why = why.ok_or_else(|| internal("nothing has a position".to_string()))?;
                let mut places = compiled.places(&self.made.design);
                return Ok(Settled::Refused {
                    diagnostics: vec![places.diagnostic(&why)],
                });
            };
            let (told, args) = self.tell(machine, drag, settle, &numbers, &strayed)?;
            if told.is_nothing() && !numbers.other_side {
                return Ok(Settled::Unchanged);
            }
            // As the build does it: formulas, spring forces and checks are not in the drag.
            let compiled = compile_for_viewer(&self.made.design, &args);
            let sources = compiled.sources(&self.made.design, args.wrapper.as_deref());
            if !sources.same_as(&self.sources) {
                return Err(QueryError::SourceChanged);
            }
            let Some((design, _)) = compiled.emitted() else {
                return Ok(Settled::Refused {
                    diagnostics: compiled.errors(&self.made.design),
                });
            };
            let mut stands = Moved {
                pose: numbers.pose,
                left: 0.0,
                end: End::Reached,
            };
            let assembled = (self.known.assemblies.iter()).find(|a| a.node == settle.assembly);
            if let Some(assembled) = assembled {
                let built = Deliverable::new(design, Some(ShapeId(assembled.shape)));
                // A number can change which parts there are, or where a joint is on them. Then only
                // the build can show it, and until it is there the parts stand where they were let
                // go.
                if let Some(pose) = as_built(assembled, drag, &built, &stands.pose.coordinates) {
                    stands.pose = pose;
                }
            }
            // What was brought back stands elsewhere if a formula sets it and something in that has
            // moved. Where it was let go counts: it gets a number too, and this is done once more.
            let there = &stands.pose.coordinates;
            let stray = told.back.iter().find(|row| {
                let joint = drag.rows()[**row].joint;
                !machine.is_same(drag, joint, &settle.at, there)
            });
            if let Some(&row) = stray {
                let at = shown_at(drag, drag.rows()[row].joint, &settle.at);
                exact.insert(row, without_noise(at));
                strayed.insert(row);
                continue;
            }
            let mut stand = machine.stand(drag, &stands);
            // This compile is what will be built, so it knows better than the others.
            let poses = machine.poses(drag, &stands.pose.members);
            let shapes = machine.shapes.as_ref();
            if let Some(pale) = shapes.and_then(|s| s.pale_in(&poses, &compiled)) {
                stand.pale = pale;
            }
            return Ok(Settled::Numbers {
                pins: told.pins,
                joints: told.joints,
                still: told.still,
                stands: Box::new(stand),
                other_side: numbers.other_side,
            });
        }
    }

    /// The numbers of a pose for the page, and for a build with them and those of the drags before.
    /// `strayed`: rows that get their number also where they stand as they were built.
    fn tell(
        &self,
        machine: &Mechanism,
        drag: &Drag,
        settle: &Settle,
        numbers: &Numbers,
        strayed: &BTreeSet<usize>,
    ) -> Result<(Told, BuildArgs), QueryError> {
        // The joints of what this drag has moved.
        let hand = drag.moved_between(&settle.from, &settle.at);
        let hand = hand.map_err(refused)?;
        let follows = self.follows(machine, drag, settle, numbers)?;
        let made = &self.made.args;
        let mut args = made.clone();
        let mut told = Told::default();
        let tried = args.joints.get_or_insert_default();
        let named = |joint: usize| machine.joints.get(&joint).ok_or_else(|| gone("joint"));
        let numbered: BTreeMap<usize, f64> = numbers.rows.iter().copied().collect();
        for (row, of) in drag.rows().iter().enumerate() {
            let shown = machine.rows.get(row).ok_or_else(|| gone("row"))?;
            let given = drag.is_given(of.joint);
            let home = !drag.is_elsewhere(of.joint, &drag.home().coordinates, &settle.at);
            let as_it_was = given && home && !strayed.contains(&row);
            let text = numbered.get(&row).filter(|_| !as_it_was);
            let text = text.map(|value| format!("{value}{}", shown.unit));
            let moved = drag.is_elsewhere(of.joint, &settle.from, &settle.at);
            let by_hand = hand.contains(&of.joint);
            if by_hand && moved && text.is_none() {
                told.back.push(row);
            }
            match &shown.of {
                RowOf::Parameter { name } => {
                    if by_hand && moved {
                        let to = text.clone().or_else(|| get(&made.sets, name));
                        told.pins.insert(name.clone(), to);
                    }
                    if let Some(text) = text.filter(|_| !follows.contains(&row)) {
                        set(&mut args.sets, name, &text);
                    }
                }
                RowOf::Joint { name } => {
                    let known = named(of.joint)?;
                    let to = text.clone().map(JointPin::Position);
                    let to = to.or_else(|| pin(made, known, shown.unit));
                    if by_hand && moved {
                        told.joints.insert(name.clone(), to);
                    } else if by_hand && !given {
                        told.still.insert(name.clone(), to);
                    }
                    if let Some(text) = text.filter(|_| !follows.contains(&row)) {
                        let position = JointValue::typed(&text, shown.unit).map_err(internal)?;
                        tried.0.insert(known.clone(), position);
                    }
                }
            }
        }
        let in_a_row = |j: &usize| drag.rows().iter().any(|row| row.joints.contains(j));
        let placed = hand.iter().filter(|j| drag.is_placed(**j) && !in_a_row(j));
        for joint in placed {
            let known = named(*joint)?;
            let unit = if machine.is_turn(*joint) { "deg" } else { "mm" };
            let to = match numbers.released.contains(joint) {
                true => Some(JointPin::Released),
                false => pin(made, known, unit),
            };
            told.joints.insert(known.to_string(), to);
        }
        for joint in &numbers.released {
            tried.0.insert(named(*joint)?.clone(), JointValue::Released);
        }
        Ok((told, args))
    }

    /// Of the rows that have a number now, those whose formula had brought them to it before this
    /// drag began: an earlier [`Settle`] of the same build has said so. Nobody has put a value in the
    /// place of the formula, so it goes on.
    fn follows(
        &self,
        machine: &Mechanism,
        drag: &Drag,
        settle: &Settle,
        now: &Numbers,
    ) -> Result<Vec<usize>, QueryError> {
        let still = |row: usize| {
            let joint = drag.rows().get(row).map(|r| r.joint);
            joint.is_some_and(|j| {
                drag::coordinate(&settle.from, j) == drag::coordinate(&settle.at, j)
            })
        };
        let formula = |row: usize| machine.rows.get(row).is_some_and(|r| r.formula);
        if !now.rows.iter().any(|&(row, _)| formula(row) && still(row)) {
            return Ok(Vec::new());
        }
        let Some(numbers) = drag
            .let_go(&settle.from, &BTreeMap::new())
            .map_err(refused)?
        else {
            return Ok(Vec::new());
        };
        let mut args = self.made.args.clone();
        let tried = args.joints.get_or_insert_default();
        let mut formulas = Vec::new();
        for &(row, value) in &numbers.rows {
            let (Some(shown), Some(of)) = (machine.rows.get(row), drag.rows().get(row)) else {
                return Err(gone("row"));
            };
            let text = format!("{value}{}", shown.unit);
            match (&shown.of, machine.joints.get(&of.joint)) {
                (RowOf::Parameter { name }, _) => {
                    let pinned = get(&args.sets, name).is_some();
                    match shown.formula && still(row) && !pinned {
                        true => formulas.push((row, of.joint, value)),
                        false => set(&mut args.sets, name, &text),
                    }
                }
                (_, Some(name)) if shown.formula && still(row) && !tried.0.contains_key(name) => {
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
        let Some(pose) = as_built(assembled, drag, &built, &numbers.pose.coordinates) else {
            return Ok(Vec::new());
        };
        let same = |&(row, joint, value): &(usize, usize, f64)| {
            let at = drag::coordinate(&pose.coordinates, joint)?;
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

    /// By row, the numbers that are not to be rounded: what somebody has typed, where it got there,
    /// and where one stands that this drag has left alone.
    fn exact(&self, drag: &Drag, settle: &Settle) -> Result<BTreeMap<usize, f64>, QueryError> {
        let home = &drag.home().coordinates;
        let away = drag.moved_between(home, &settle.at).map_err(refused)?;
        let of = |(row, joint): (usize, usize)| {
            let at = shown_at(drag, joint, &settle.at);
            // A turn without a range is numbered over the turns after which its train stands as before.
            let free = self.is_turn(joint) && drag.range(joint).is_none();
            let over = drag.numbered_over(joint).filter(|_| free);
            let numbered = |v: &f64| over.is_none_or(|turns| v.abs() <= 180.0 * turns);
            let is_there = |v: &f64| (at - v).abs() <= THERE && numbered(v);
            let typed = settle.typed.iter().rev().find(|t| t.0 as usize == row);
            let typed = typed.map(|t| t.1).filter(is_there);
            let left_alone = !drag.is_elsewhere(joint, &settle.from, &settle.at);
            let value = typed.or_else(|| left_alone.then(|| without_noise(at)))?;
            away.contains(&joint).then_some((row, value))
        };
        let rows = drag.rows().iter().map(|row| row.joint).enumerate();
        Ok(rows.filter_map(of).collect())
    }

    /// A joint has the same position in both, as the numbers are rounded.
    fn is_same(&self, drag: &Drag, joint: usize, a: &Coordinates, b: &Coordinates) -> bool {
        let turns = self.is_turn(joint);
        let least = if turns { 0.01 } else { 0.001 };
        let apart = shown_at(drag, joint, a) - shown_at(drag, joint, b);
        let apart = if turns {
            (apart + 180.0).rem_euclid(360.0) - 180.0
        } else {
            apart
        };
        apart.abs() <= least
    }

    fn stand(&self, drag: &Drag, moved: &Moved) -> Stand {
        let at: Coordinates = moved.pose.coordinates.clone();
        let value = |joint: usize| {
            let at = drag::coordinate(&at, joint);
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
        let poses = self.poses(drag, &moved.pose.members);
        let followed = self.shapes.as_ref();
        let followed = followed.map(|s| s.follow(&poses, &drag.home().coordinates, &at));
        let mut with_parts = self.moved(&poses);
        let (mut squeezed, mut pale) = (Vec::new(), Vec::new());
        if let Some(followed) = followed {
            with_parts.extend(followed.moved);
            with_parts.sort_by_key(|m| m.node);
            squeezed = followed.squeezed;
            squeezed.sort_by_key(|s| s.node);
            pale.extend(followed.pale);
        }
        Stand {
            moved: with_parts,
            squeezed,
            pale,
            turns: (self.glide.iter())
                .map(|edge| edge.turned(&drag.home().coordinates, &at))
                .collect(),
            values: drag.rows().iter().map(|row| value(row.joint)).collect(),
            left: moved.left,
            end,
            at,
        }
    }

    /// Where the members are when they stand `there`, seen from their places in the scene.
    fn poses(&self, drag: &Drag, there: &[Option<Transform>]) -> Vec<Option<Pose>> {
        let pairs = drag.home().members.iter().zip(there);
        pairs
            .map(|(home, there)| {
                let [home, there] = [home, there].map(|t| t.as_ref().and_then(pose_of));
                Some(home?.inverse().then(&there?))
            })
            .collect()
    }

    /// The nodes that are away from their places when the members are.
    fn moved(&self, poses: &[Option<Pose>]) -> Vec<proto::Moved> {
        let mut out = Vec::new();
        for (nodes, pose) in self.nodes.iter().zip(poses) {
            if let Some(pose) = pose.filter(|p| !p.is_still()) {
                out.extend(nodes.iter().map(|&node| proto::Moved { node, pose }));
            }
        }
        out
    }
}

/// How far two poses may be apart and still count as one, mm.
const SAME_PLACE: f64 = 1e-3;

/// Where another build of the design has everything, as a pose a drag can go on from. `None` when it
/// is no such pose, because its parts or its joints are not the same. Its turns are those next to
/// `near`: frames do not say how many turns are between them.
fn as_built(
    assembled: &Assembled,
    drag: &Drag,
    built: &Deliverable<'_>,
    near: &Coordinates,
) -> Option<drag::Pose> {
    same_bodies(assembled, built).ok()?;
    let read = joint_values(&built.design, &built.graph, &built.solved);
    let home = &drag.home().coordinates;
    let read = read.into_iter().zip(home);
    let coordinates = read.map(|(q, home)| q.unwrap_or_else(|| home.clone()));
    let mut coordinates = coordinates.collect();
    drag.turns_next_to(&mut coordinates, near);
    let pose = drag.pose_of(&coordinates).ok()?;
    let near = |(a, b): (&Option<Transform>, &Option<Transform>)| match (a, b) {
        (Some(a), Some(b)) => a
            .trans
            .iter()
            .zip(b.trans)
            .all(|(a, b)| (a - b).abs() <= SAME_PLACE),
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
    // `datum configure` compiles one part function alone, which tells nothing of its joints.
    if drag.is_some() && made.args.function.is_some() {
        let why = "`datum configure` shows one part function by itself: its parts cannot be moved \
                   by hand here. Show the design with `datum mcp` to move them";
        return Err(QueryError::Kernel { why: why.into() });
    }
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
        glide: Vec::new(),
        shapes: None,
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
                connector.and_then(|c| c.kind.mech_joint()) == Some(design.motion_ref(joint).joint)
            })
        };
        for (name, joint) in report.names.iter().filter(|(_, j)| of_this(*j)) {
            let (Some(source), Some(kind)) = (
                report.sources.get(*joint),
                design.mech_joints.get(design.motion_ref(*joint).joint),
            ) else {
                continue;
            };
            let unit = if name.angular { "deg" } else { "mm" };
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
                unranged: kind
                    .coordinate(design.motion_ref(*joint).component)
                    .range
                    .is_none(),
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
            let at = drag::coordinate(&drag.home().coordinates, row.joint);
            let range = drag.range(row.joint);
            machine.rows.push(MachineRow {
                of: of.clone(),
                unit: limit.unit.clone(),
                value: drag.shown(row.joint, at.unwrap_or_default()),
                range: range.map(|(a, b)| [a, b].map(|end| drag.shown(row.joint, end))),
                drawn,
                source: limit.source.clone(),
            });
            let set_by = report.sources.get(row.joint).map(|s| &s.set_by);
            mechanism.rows.push(Shown {
                of,
                formula: matches!(
                    set_by,
                    Some(SetBy::Formula { .. } | SetBy::Parameter { formula: true, .. })
                ),
                unit: if limit.unit == "deg" { "deg" } else { "mm" },
            });
        }
        machine.home = drag.home().coordinates.clone();
        let shapes = Shapes::new(assembled, &emitted, compiled, drag);
        let mut along = mechanism.nodes.clone();
        for (member, node) in shapes.carried() {
            if let Some(with) = along.get_mut(member) {
                with.push(node);
            }
        }
        for edge in drag.glide_tree() {
            if let Some(&parent) = mechanism.nodes[edge.parent].first() {
                for &node in &along[edge.child] {
                    machine.glide.push(proto::GlideLink {
                        parent,
                        node,
                        origin: edge.origin,
                        axis: edge.axis,
                    });
                    mechanism.glide.push(edge.clone());
                }
            }
        }
        mechanism.shapes = Some(shapes);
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
        "{REMARK}{}: {} joints, {} rows, {ranged} with the range of the drawn pose",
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
            eprintln!("{REMARK}as drawn (joints {joints:?}) the design does not compile");
            return None;
        };
        let there = Deliverable::new(design, Some(ShapeId(assembled.shape)));
        same_bodies(assembled, &there).ok()?;
        Some((there.design.into_owned(), there.graph))
    });
}

/// By member, the nodes that stand where it does, with what is fitted into it.
fn nodes(assembled: &Assembled, here: &Deliverable<'_>) -> Vec<Vec<u32>> {
    let placed = &assembled.placed;
    let mut nodes: Vec<Vec<u32>> = (placed.members.iter())
        .map(|node| node.iter().copied().collect())
        .collect();
    let pieces = datum_core::fitted::bodies(&here.design, &here.graph, &[]);
    for (piece, node) in placed.nodes_of(&pieces) {
        if let Some(with) = nodes.get_mut(piece.goes_with.member()) {
            with.extend(node);
        }
    }
    nodes
}

/// Where a joint is, as the source writes it.
fn shown_at(drag: &Drag, joint: usize, at: &Coordinates) -> f64 {
    let at = drag::coordinate(at, joint);
    drag.shown(joint, at.unwrap_or_default())
}

/// As it was before it was read from the frames.
fn without_noise(shown: f64) -> f64 {
    (shown * 1e9).round() / 1e9
}

/// The value given for the parameter `name`.
fn get(sets: &[String], name: &str) -> Option<String> {
    let given = |set: &String| {
        let (known, value) = set.split_once('=')?;
        (known == name).then(|| value.to_owned())
    };
    sets.iter().rev().find_map(given)
}

/// The value given for a joint, as typed.
fn pin(args: &BuildArgs, name: &JointName, unit: &str) -> Option<JointPin> {
    Some(match *args.joints.as_ref()?.0.get(name)? {
        JointValue::Released => JointPin::Released,
        JointValue::Position(at) if unit == "deg" => {
            JointPin::Position(spelled(at.to_degrees(), unit))
        }
        JointValue::Position(at) => JointPin::Position(spelled(at, unit)),
    })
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

#[cfg(test)]
mod drags;
#[cfg(test)]
mod tests {
    use super::super::build::{construct, BuildArgs, Outcome};
    use super::super::protocol::Summary;
    use super::*;
    use datum_view_proto::{Arrangement, BBox, Scene};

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

    pub(super) struct Left {
        pub _dir: tempfile::TempDir,
        pub made: Made,
        pub scene: Scene,
        pub known: Members,
        pub sources: Sources,
        summary: Summary,
    }

    fn built(args: BuildArgs) -> Left {
        built_of(LIFT, args)
    }

    pub(super) fn built_of(source: &str, args: BuildArgs) -> Left {
        let dir = tempfile::tempdir().unwrap();
        // Its own project file, so one further up is not looked for.
        std::fs::write(dir.path().join("datum.toml"), "").unwrap();
        let design = dir.path().join("lift.datum");
        std::fs::write(&design, source).unwrap();
        let compiled = compile_for_viewer(&design, &args);
        let sources = compiled.sources(&design, None);
        let built = match construct(&design, &args, &compiled, None) {
            Outcome::Built(built) => *built,
            Outcome::Rejected(why) => panic!("{why:?}"),
        };
        Left {
            known: Members::of(&built.scene, built.assembled),
            scene: built.scene,
            summary: built.summary,
            made: Made { design, args },
            sources,
            _dir: dir,
        }
    }

    impl Left {
        pub fn motion(&self) -> Result<Motion, QueryError> {
            Motion::of(self.made.clone(), self.known.clone(), self.sources.clone())
        }

        pub(super) fn node(&self, name: &str) -> u32 {
            let mut found = self.known.assemblies.iter().filter_map(|nodes| {
                let member = nodes.names.iter().position(|n| n == name)?;
                nodes.placed.members[member]
            });
            found.next().unwrap()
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

    /// A carriage with a post at X = 260 mm on a path, and a pinion on the post that a rack
    /// drives, pitch radius 6 mm (#573).
    const GEAR: &str = r#"
struct Fit { d: Length }

fn main() {
    process fdm;
    let z = datum_z();
    let path = point_path([(240mm, 0mm, 0mm), (270mm, 0mm, 0mm), (300mm, 0mm, 0mm)], (0, 0, 1));
    let rack = rack_along(path, 1mm, 20deg, 6mm, (6.5mm, 5mm), (-1, 0), 4.292036732mm, 58mm);
    let post = move(cylinder(3mm, 8mm, z), 260mm, 0mm, 0mm);
    let carriage = fuse(move(box(16mm, 16mm, 3mm), 252mm, -12mm, -3mm), post);
    let bore = move(cylinder(3.6mm, 4mm, z), 260mm, 0mm, 3mm);
    let wheel = rotate(spur_gear(1mm, 12, 20deg, 4mm), 0, 0, 1, 15deg);
    let pinion = cut(move(wheel, 260mm, 0mm, 3mm), bore);

    let mark = on_path(cylinder(1mm, 1mm, z), path, 20mm);
    rail_along(rack, provide(carriage.rail, Fit { d: 4mm }, mark), path, 14mm, 46mm);
    let axle = move(cylinder(3mm, 5mm, z), 260mm, 0mm, 3mm);
    pivot(provide(carriage.post, Fit { d: 3mm }, axle), provide(pinion.hub, Fit { d: 3.6mm }, bore));
    rack_drive(rack, pinion);
    emit assembly(rack, carriage, pinion);
}
"#;

    #[test]
    fn the_scene_links_a_pinion_to_its_carriage_about_the_post() {
        let gear = built_of(GEAR, BuildArgs::default());
        let motion = gear.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let [rack, carriage, pinion] = ["rack", "carriage", "pinion"].map(|n| gear.node(n));
        let links: Vec<_> = machine.glide.iter().map(|l| (l.parent, l.node)).collect();
        assert_eq!(links, [(rack, carriage), (carriage, pinion)]);
        let [x, y, z] = machine.glide[1].origin;
        assert!((x - 260.0).abs() < 1e-6 && y.abs() < 1e-6, "{x} {y}");
        assert!((0.0..=8.0).contains(&z), "{z}");

        let stand = motion.move_row(&MoveRow {
            drag: 1,
            assembly: machine.assembly,
            row: 0,
            value: 26.0,
            from: machine.home.clone(),
        });
        let Stand { moved, turns, .. } = stand.unwrap();
        let goal = Arrangement {
            moved,
            ..Arrangement::default()
        };
        let links = machine.glide.iter().zip(turns);
        let mid = Arrangement::default().toward_linked(&goal, 0.5, links);
        for node in [carriage, pinion] {
            let axis = mid.pose(node).unwrap().point([260.0, 0.0, 5.0]);
            for (got, want) in axis.into_iter().zip([263.0, 0.0, 5.0]) {
                assert!((got - want).abs() < 1e-3, "{node}: {axis:?}");
            }
        }
        // 6 mm on a 6 mm pitch radius: half a radian by the middle.
        let turn = mid.pose(pinion).unwrap().turn[2].abs();
        assert!((turn - 0.25f64.sin()).abs() < 1e-3, "{turn}");
    }

    /// Between two answers every part is drawn where an answer for that value of the row has it.
    fn glides_as_it_moves(motion: &Motion, [a, b]: [f64; 2]) {
        let machine = &motion.movable.machines[0];
        let to = |value: f64| {
            let stand = row_to(motion, 0, 0, value, &machine.home);
            assert_eq!(stand.end, StandEnd::Reached, "{value}: {}", stand.left);
            let moved = stand.moved.clone();
            let there = Arrangement {
                moved,
                ..Arrangement::default()
            };
            (there, stand.turns)
        };
        let ((from, before), (goal, after)) = (to(a), to(b));
        let by = after.iter().zip(&before).map(|(b, a)| b - a);
        let links: Vec<_> = machine.glide.iter().zip(by).collect();
        for t in [0.1, 0.5, 0.77] {
            let drawn = from.toward_linked(&goal, t, links.iter().copied());
            let (stands, _) = to(a + (b - a) * t);
            for part in &machine.parts {
                let [drawn, stands] =
                    [&drawn, &stands].map(|a| a.pose(part.node).copied().unwrap_or(Pose::STILL));
                for point in [[0.0; 3], [30.0, 0.0, 5.0], [0.0, 30.0, -5.0]] {
                    let (got, want) = (drawn.point(point), stands.point(point));
                    let off = (0..3).map(|k| (got[k] - want[k]).abs()).fold(0.0, f64::max);
                    assert!(off < 1e-4, "{a} to {b} at {t}: {part:?} is {off} mm off");
                }
            }
        }
    }

    // Value: protects=a pinion, a planet and the shaft of a gearbox are drawn on the way they turn, however far one answer
    // is from the next; fails_when=the turns of an answer are missing, in another order than the links or of the wrong
    // sense; why_new=#640; seam=the motion child, with the real kernel
    #[test]
    fn between_two_answers_gears_are_drawn_the_way_they_turn_640() {
        // The rail as drawn stands at 20 mm: 22 mm is the way of the issue, 210 degrees.
        let rack = built_of(GEAR, BuildArgs::default()).motion().unwrap();
        glides_as_it_moves(&rack, [20.0, 42.0]);
        glides_as_it_moves(&rack, [45.0, 15.0]);
        // The hand of the example; its crank turns 12.25 times as far.
        let example = include_str!("../../../../examples/planetary_gearbox.datum");
        let gearbox = built_of(example, BuildArgs::default()).motion().unwrap();
        glides_as_it_moves(&gearbox, [0.0, 25.0]);
        glides_as_it_moves(&gearbox, [28.0, 3.0]);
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
        // What a build says of the joints when it is asked, for `show`.
        let said = built(BuildArgs {
            joints: Some(Default::default()),
            ..BuildArgs::default()
        });
        let said = said.summary.joints.expect("asked");
        let arm = said.iter().find(|j| j.name.members[1] == "arm").unwrap();
        assert!(arm.angular);
        assert!((arm.position.unwrap() - 10f64.to_radians()).abs() < 1e-12);
        assert!(
            arm.source.as_ref().unwrap().excerpt.contains("10deg"),
            "{arm:?}"
        );
        assert!(before.summary.joints.is_none(), "not asked");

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
            from: machine.home.clone(),
            at: turned.at,
            typed: Vec::new(),
        });
        let Settled::Numbers {
            pins,
            joints,
            stands,
            other_side,
            ..
        } = settled.unwrap()
        else {
            panic!("numbers")
        };
        assert!(!other_side);
        let (name, value) = pins.first_key_value().unwrap();
        let value = value.as_ref().unwrap();
        assert!(name.contains("hub") && value.starts_with('7'), "{pins:?}");
        let joint = &machine.joints.iter().find(|j| joints.contains_key(&j.name));
        assert_eq!(joint.unwrap().own.map(f64::round), Some(10.0));
        assert_eq!(
            joints.values().next(),
            Some(&Some(JointPin::Position("-37deg".into())))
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
            from: machine.home.clone(),
            at: machine.home.clone(),
            typed: Vec::new(),
        };
        assert_eq!(motion.settle(&still).unwrap(), Settled::Unchanged);
    }

    // Value: protects=a pivot let go past half a turn goes on from where it is; fails_when=the
    // pose reads -90 degrees for 270, which is outside of its range.
    #[test]
    fn a_turn_past_half_stays_where_it_was_let_go() {
        let wide = LIFT.replace("-90deg, 90deg, 10deg", "0deg, 300deg, 10deg");
        let left = built_of(&wide, BuildArgs::default());
        let motion = left.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let (arm, _) = row(machine, "`arm`");
        let turned = row_to(&motion, 0, arm, 270.0, &machine.home);
        assert_eq!(turned.end, StandEnd::Reached);
        let (_, _, stands) = settled(&motion, 0, &machine.home, &turned.at);
        let value = stands.values[arm as usize];
        assert!((value - 270.0).abs() < 1e-6, "{value}");
        // Until the new scene is there the next drag starts from here.
        let (hub, _) = row(machine, "hub");
        let lifted = row_to(&motion, 0, hub, 2.0, &stands.at);
        let (pins, _, _) = settled(&motion, 0, &stands.at, &lifted.at);
        assert_eq!(pins.len(), 1);
    }

    // Value: protects=a release that is refused says which joint and why, with its code and its line;
    // fails_when=the error has neither.
    #[test]
    fn a_refused_release_names_the_joint() {
        let left = built(BuildArgs::default());
        let motion = left.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let mut at = machine.home.clone();
        // The arm, which its range keeps within 90 degrees.
        at[2][0] = 2.0;
        let settled = motion.settle(&Settle {
            drag: 1,
            assembly: machine.assembly,
            from: machine.home.clone(),
            at,
            typed: Vec::new(),
        });
        let Settled::Refused { diagnostics } = settled.unwrap() else {
            panic!("refused")
        };
        let [why] = diagnostics.as_slice() else {
            panic!("{diagnostics:?}")
        };
        assert_eq!(why.code.as_deref(), Some("E0773"), "{why:?}");
        let source = why.source.as_ref().expect("a place");
        assert!(source.excerpt.contains("pivot("), "{source:?}");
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
            from: machine.home.clone(),
            at: moved.unwrap().at,
            typed: Vec::new(),
        });
        assert_eq!(settled, Err(QueryError::SourceChanged));
        assert_eq!(left.motion().err(), Some(QueryError::SourceChanged));
    }

    // Value: protects=in `datum configure`, where nothing is known of the joints, the user is told
    // why nothing moves; fails_when=it is an internal error, or the parts are called fixed.
    #[test]
    fn a_part_function_alone_says_why_nothing_moves() {
        let left = built(BuildArgs {
            function: Some("machine".into()),
            sets: vec!["hub=4.5mm".into()],
            ..BuildArgs::default()
        });
        let why = left.motion().err().unwrap().to_string();
        assert!(why.contains("datum configure"), "{why}");
    }

    /// A gripper: its second finger follows the first by a formula. An
    /// arm that turns almost all the way round. A door on two hinges with a
    /// position each.
    pub(super) const MORE: &str = r#"
struct Seat { d: Length }
fn body(n: Count) -> Solid { return box(10mm + 1mm * n, 10mm, 4mm); }
fn up(x: Length, y: Length, z: Length) -> Solid { return move(cylinder(6mm, 4mm, datum_z()), x, y, z); }
fn along(y: Length) -> Solid { return move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 1, 0, 90deg), 0mm, y, 0mm); }
fn pin() -> Seat { return Seat { d: 6mm }; }
fn bore() -> Seat { return Seat { d: 6.6mm }; }
fn gripper(open: Length) -> Part {
    let base = body(1); base.name = "base";
    let one = move(body(2), 0mm, 30mm, 0mm); one.name = "one";
    let two = move(body(3), 0mm, 60mm, 0mm); two.name = "two";
    rail(provide(base.a, pin(), along(30mm)), provide(one.a, bore(), along(30mm)), 0mm, 20mm, open);
    rail(provide(base.b, pin(), along(60mm)), provide(two.b, bore(), along(60mm)), -20mm, 20mm, 1mm - open);
    return assembly(base, one, two);
}
fn arm() -> Part {
    let foot = move(body(4), 0mm, 200mm, 0mm); foot.name = "foot";
    let upper = move(body(5), 0mm, 200mm, 10mm); upper.name = "upper";
    let hand = move(body(6), 50mm, 200mm, 20mm); hand.name = "hand";
    pivot(provide(foot.a, pin(), up(0mm, 200mm, 0mm)), provide(upper.a, bore(), up(0mm, 200mm, 0mm)), -170deg, 170deg, 0deg);
    pivot(provide(upper.b, pin(), up(30mm, 200mm, 10mm)), provide(hand.b, bore(), up(30mm, 200mm, 10mm)), -170deg, 170deg, 90deg);
    return assembly(foot, upper, hand);
}
fn hung() -> Part {
    let frame = move(body(7), 0mm, 400mm, 0mm); frame.name = "frame";
    let door = move(body(8), 0mm, 400mm, 10mm); door.name = "door";
    pivot(provide(frame.low, pin(), up(0mm, 400mm, 0mm)), provide(door.low, bore(), up(0mm, 400mm, 0mm)), 0deg, 110deg, 30deg);
    pivot(provide(frame.high, pin(), up(0mm, 400mm, 90mm)), provide(door.high, bore(), up(0mm, 400mm, 90mm)), 0deg, 110deg, 30deg);
    return assembly(frame, door);
}
fn main() { process fdm; emit gripper(4mm); emit arm(); emit hung(); }
"#;

    pub(super) fn row_to(
        motion: &Motion,
        machine: usize,
        row: u32,
        value: f64,
        from: &Coordinates,
    ) -> Stand {
        let to = MoveRow {
            drag: 1,
            assembly: motion.movable.machines[machine].assembly,
            row,
            value,
            from: from.clone(),
        };
        let mut stand = motion.move_row(&to).unwrap();
        while stand.end == StandEnd::Underway {
            let from = stand.at.clone();
            stand = motion.move_row(&MoveRow { from, ..to.clone() }).unwrap();
        }
        stand
    }

    pub(super) type Numbered = (
        BTreeMap<String, Option<String>>,
        BTreeMap<String, Option<JointPin>>,
        Box<Stand>,
    );

    pub(super) fn settled(
        motion: &Motion,
        machine: usize,
        from: &Coordinates,
        at: &Coordinates,
    ) -> Numbered {
        let settle = Settle {
            drag: 1,
            assembly: motion.movable.machines[machine].assembly,
            from: from.clone(),
            at: at.clone(),
            typed: Vec::new(),
        };
        match motion.settle(&settle).unwrap() {
            Settled::Numbers {
                pins,
                joints,
                still,
                stands,
                ..
            } => {
                assert!(still.is_empty(), "{still:?}");
                (pins, joints, stands)
            }
            other => panic!("{other:?}"),
        }
    }

    // Value: protects=a part grabbed again before the new scene is there starts where it stands,
    // also one that a formula has moved, and dragging the others does not put a number in the place
    // of the formula; fails_when=Settle answers two poses, or pins what only followed.
    #[test]
    fn what_a_formula_moves_stands_in_one_pose_and_stays_a_formula() {
        let before = built_of(MORE, BuildArgs::default());
        let motion = before.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let (open, _) = row(machine, "open");
        let (other, _) = row(machine, "`two`");
        let there = row_to(&motion, 0, open, 9.0, &machine.home);
        let (pins, joints, stands) = settled(&motion, 0, &machine.home, &there.at);
        assert_eq!((pins.len(), joints.len()), (1, 0), "{joints:?}");
        let two = before.node("two");
        let x = |stand: &Stand| {
            let two = stand.moved.iter().find(|m| m.node == two);
            two.unwrap().pose.shift[0]
        };
        assert!((x(&stands) + 5.0).abs() < 1e-6, "{stands:?}");
        assert!((stands.values[other as usize] + 8.0).abs() < 1e-6);

        // From there the same machine goes on without a jump.
        let from = stands.at.clone();
        let on = row_to(&motion, 0, open, 9.5, &from);
        assert!((x(&on) - x(&stands)).abs() < 1e-6, "{on:?}");
        let (pins, joints, stands) = settled(&motion, 0, &from, &on.at);
        assert_eq!((pins.len(), joints.len()), (1, 0), "{joints:?}");
        assert!((x(&stands) + 5.5).abs() < 1e-6, "{stands:?}");

        // Somebody who pulls at the second finger wants its number.
        let on = row_to(&motion, 0, other, 7.0, &stands.at);
        let (_, joints, _) = settled(&motion, 0, &stands.at, &on.at);
        assert_eq!(
            joints.values().next(),
            Some(&Some(JointPin::Position("7mm".into())))
        );
    }

    fn position(text: &str) -> Option<JointPin> {
        Some(JointPin::Position(text.into()))
    }

    // Value: protects=of drags one after the other in one build each says what it has moved, and what
    // it brought back to where the build has it gets what the build was made with; fails_when=an
    // earlier drag's value is said again over what another tab has set since, or one that was
    // brought back is left at the value of the drag before.
    #[test]
    fn a_drag_says_what_it_has_moved_and_no_more() {
        let first = built(BuildArgs {
            joints: Some(Default::default()),
            ..BuildArgs::default()
        });
        let motion = first.motion().unwrap();
        let turns = motion.machines[0].joints.values();
        let turn = turns.clone().find(|n| n.members[1] == "arm").unwrap();
        let tried = [(turn.clone(), JointValue::Position(33.3333_f64.to_radians()))];
        let hub = row(&motion.movable.machines[0], "hub").1.of.clone();
        let RowOf::Parameter { name: hub } = hub else {
            panic!("{hub:?}");
        };
        let given = built(BuildArgs {
            sets: vec![format!("{hub}=6.5mm")],
            joints: Some(tried.to_vec().into()),
            ..BuildArgs::default()
        });
        let turn = turn.to_string();
        for (before, up, turned) in [
            (first, None, None),
            (given, Some("6.5mm".to_string()), position("33.3333deg")),
        ] {
            let motion = before.motion().unwrap();
            let machine = &motion.movable.machines[0];
            let (lift, arm) = (row(machine, "hub").0, row(machine, "`arm`").0);
            let home = &machine.home;
            let value = |row: u32| machine.rows[row as usize].value;
            let to = |row, value, from: &Coordinates| row_to(&motion, 0, row, value, from).at;
            let only = |to: &Option<String>| BTreeMap::from([(hub.clone(), to.clone())]);
            let turned_to = |to: &Option<JointPin>| BTreeMap::from([(turn.clone(), to.clone())]);

            let (pins, joints, one) = settled(&motion, 0, home, &to(lift, 7.0, home));
            assert_eq!(pins, only(&Some("7mm".into())));
            assert!(joints.is_empty(), "{joints:?}");
            // The other part alone, with the first where it was let go.
            let (pins, joints, two) = settled(&motion, 0, &one.at, &to(arm, -37.0, &one.at));
            assert!(pins.is_empty(), "{pins:?}");
            assert_eq!(joints, turned_to(&position("-37deg")));
            assert_eq!(two.values[lift as usize], 7.0);
            assert_eq!(two.moved.len(), 2);
            // The first back and the other on, before anything of it was built.
            let back = to(lift, value(lift), &two.at);
            let (pins, joints, on) = settled(&motion, 0, &two.at, &to(arm, 20.0, &back));
            assert_eq!(pins, only(&up));
            assert_eq!(joints, turned_to(&position("20deg")));
            // Taken and let go at the same place.
            let nothing = Settle {
                drag: 1,
                assembly: machine.assembly,
                from: on.at.clone(),
                at: on.at.clone(),
                typed: Vec::new(),
            };
            assert_eq!(motion.settle(&nothing).unwrap(), Settled::Unchanged);
            let (pins, joints, home) = settled(&motion, 0, &on.at, &to(arm, value(arm), &on.at));
            assert!(pins.is_empty(), "{pins:?}");
            assert_eq!(joints, turned_to(&turned));
            assert!(home.moved.is_empty(), "{home:?}");
        }
    }

    // Value: protects=a part that is put where the build has it stands there also where a formula has
    // moved it since, and the formula counts again where it gives that place; fails_when=what was
    // brought back always gets the formula, or never.
    #[test]
    fn what_is_brought_back_gets_its_formula_only_if_that_puts_it_there() {
        let before = built_of(MORE, BuildArgs::default());
        let motion = before.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let (open, _) = row(machine, "open");
        let (two, told) = row(machine, "`two`");
        let RowOf::Joint { name } = &told.of else {
            panic!("{told:?}");
        };
        let home = &machine.home;
        let to = |row, value, from: &Coordinates| row_to(&motion, 0, row, value, from).at;
        let joint = |to: Option<JointPin>| BTreeMap::from([(name.clone(), to)]);

        let (_, joints, away) = settled(&motion, 0, home, &to(two, 7.0, home));
        assert_eq!(joints, joint(position("7mm")));
        let (_, joints, _) = settled(&motion, 0, &away.at, &to(two, -3.0, &away.at));
        assert_eq!(joints, joint(None));

        let (_, joints, followed) = settled(&motion, 0, home, &to(open, 9.0, home));
        assert!(joints.is_empty());
        let value = |stand: &Stand| stand.values[two as usize];
        assert!((value(&followed) + 8.0).abs() < 1e-6, "{followed:?}");
        let back = to(two, -3.0, &followed.at);
        let (pins, joints, stands) = settled(&motion, 0, &followed.at, &back);
        assert!(pins.is_empty(), "{pins:?}");
        assert_eq!(joints, joint(position("-3mm")));
        assert!((value(&stands) + 3.0).abs() < 1e-6, "{stands:?}");
    }

    // Value: protects=a parameter whose default is a formula goes on following it in the second drag
    // of a build, as it does in the first; fails_when=the pose has it where the first drag left it.
    #[test]
    fn a_parameter_that_follows_another_goes_on_following() {
        let source = MORE.replace(
            "fn gripper(open: Length)",
            "fn gripper(open: Length, other: Length = 1mm - open)",
        );
        let source = source.replace("-20mm, 20mm, 1mm - open)", "-20mm, 20mm, other)");
        let before = built_of(&source, BuildArgs::default());
        let motion = before.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let ((open, _), (other, told)) = (row(machine, "open"), row(machine, "other"));
        assert!(matches!(told.of, RowOf::Parameter { .. }), "{told:?}");
        let mut from = machine.home.clone();
        for to in [9.0, 12.0] {
            let there = row_to(&motion, 0, open, to, &from);
            let (pins, joints, stands) = settled(&motion, 0, &from, &there.at);
            assert_eq!((pins.len(), joints.len()), (1, 0), "{pins:?} {joints:?}");
            let value = stands.values[other as usize];
            assert!((value - (1.0 - to)).abs() < 1e-6, "{to}: {value}");
            from = stands.at;
        }
    }

    // Value: protects=a typed number is built with all its digits, but only one that its range
    // allows; fails_when=it is rounded, or `9.0000005mm` goes to a build that refuses it.
    #[test]
    fn a_typed_number_is_kept_where_the_range_allows_it() {
        let before = built(BuildArgs::default());
        let motion = before.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let (lift, arm) = (row(machine, "hub").0, row(machine, "`arm`").0);
        for (row, typed, text) in [
            (lift, 7.9375, "7.9375mm"),
            (arm, 7.9375, "7.9375deg"),
            (lift, 9.000_000_5, "9mm"),
            (arm, 90.000_000_5, "90deg"),
            // It did not get there.
            (lift, 20.0, "9mm"),
        ] {
            let there = row_to(&motion, 0, row, typed, &machine.home);
            let settle = Settle {
                drag: 1,
                assembly: machine.assembly,
                from: machine.home.clone(),
                at: there.at,
                typed: vec![(row, typed)],
            };
            let Settled::Numbers { pins, joints, .. } = motion.settle(&settle).unwrap() else {
                panic!("numbers of {typed}");
            };
            let joints = joints.into_values().flatten().map(|pin| match pin {
                JointPin::Position(text) => text,
                JointPin::Released => "released".into(),
            });
            let said: Vec<String> = pins.into_values().flatten().chain(joints).collect();
            assert_eq!(said, [text]);
        }
    }

    // Value: protects=a typed angle past half a turn is built with all its digits where the gears behind the pivot ask for more
    // than one turn; fails_when=it is rounded there, or kept past what the train is numbered over; why_new=only half a turn was
    // kept, found by a second reader; seam=none
    #[test]
    fn a_typed_angle_is_kept_as_far_as_its_train_is_numbered() {
        let wheel = |name: &str, teeth: u32, x: f64, spin: f64| {
            format!(
                "let {name} = move(cut(rotate(spur_gear(1mm, {teeth}, 20deg, 6mm), 0, 0, 1, {spin}deg), \
                 move(cylinder(6.6mm, 20mm, datum_z()), 0mm, 0mm, -5mm)), {x}mm, 0mm, 0mm);\n\
                 pivot(provide(plate.{name}, Seat {{ d: 6mm }}, pin({x}mm)), provide({name}.bore, Seat {{ d: 6.6mm }}, pin({x}mm)));\n"
            )
        };
        let source = format!(
            "struct Seat {{ d: Length }}\n\
             fn pin(x: Length) -> Solid {{ return move(cylinder(6mm, 20mm, datum_z()), x, 0mm, -10mm); }}\n\
             fn main() {{ process fdm;\n\
             let plate = fuse(move(box(80mm, 40mm, 5mm), -20mm, -20mm, -10mm), pin(0mm), pin(21.1mm));\n{}{}\
             gear_drive(first, second);\nemit assembly(plate, first, second); }}\n",
            wheel("first", 24, 0.0, 0.0),
            wheel("second", 18, 21.1, 10.0)
        );
        let before = built_of(&source, BuildArgs::default());
        let motion = before.motion().unwrap();
        let machine = &motion.movable.machines[0];
        // 24 teeth on 18: everything stands as before after three turns, so half of these to either side are numbers.
        for (typed, text) in [
            (170.123456, "170.123456deg"),
            (370.123456, "370.123456deg"),
            (-539.123456, "-539.123456deg"),
        ] {
            let there = row_to(&motion, 0, 0, typed, &machine.home);
            let settle = Settle {
                drag: 1,
                assembly: machine.assembly,
                from: machine.home.clone(),
                at: there.at,
                typed: vec![(0, typed)],
            };
            let Settled::Numbers { pins, joints, .. } = motion.settle(&settle).unwrap() else {
                panic!("numbers of {typed}");
            };
            let joints = joints.into_values().flatten().filter_map(|pin| match pin {
                JointPin::Position(text) => Some(text),
                JointPin::Released => None,
            });
            let said: Vec<String> = pins.into_values().flatten().chain(joints).collect();
            assert_eq!(said, [text]);
        }
    }

    // Value: protects=of two hinges with a position each one gets the number and the other is
    // released, and a build with both is good; fails_when=the released one is not told.
    #[test]
    fn the_second_hinge_is_released() {
        let before = built_of(MORE, BuildArgs::default());
        let motion = before.motion().unwrap();
        let machine = &motion.movable.machines[2];
        let there = row_to(&motion, 2, 0, 70.0, &machine.home);
        let (_, joints, _) = settled(&motion, 2, &machine.home, &there.at);
        let names = motion.machines[2].joints.values();
        let names: Vec<_> = names.filter(|n| n.assembly == "hung").collect();
        let pins: Vec<_> = names.iter().map(|n| &joints[&n.to_string()]).collect();
        assert_eq!(pins, [&position("70deg"), &Some(JointPin::Released)]);
        let tried = motion.machines[2]
            .joints
            .values()
            .zip(pins)
            .map(|(name, pin)| {
                let value = match pin.as_ref().unwrap() {
                    JointPin::Position(text) => JointValue::typed(text, "deg").unwrap(),
                    JointPin::Released => JointValue::Released,
                };
                (name.clone(), value)
            });
        // (`built_of` panics when it is rejected.)
        built_of(
            MORE,
            BuildArgs {
                joints: Some(tried.collect::<Vec<_>>().into()),
                ..BuildArgs::default()
            },
        );
    }

    // Value: protects=a part that is stuck at the end of a range gets to the pointer another way, in
    // steps a page can draw; fails_when=there is no way, or it jumps.
    #[test]
    fn a_stuck_part_goes_another_way_in_small_steps() {
        let before = built_of(MORE, BuildArgs::default());
        let motion = before.motion().unwrap();
        let machine = &motion.movable.machines[1];
        // Almost half a turn to one side, and the pointer is on the other: the range ends in between.
        let bent = row_to(&motion, 1, 0, 165.0, &machine.home);
        let goal = row_to(&motion, 1, 0, -165.0, &machine.home);
        let held = before.bbox("upper").max;
        let upper = before.node("upper");
        let pose = goal.moved.iter().find(|m| m.node == upper).unwrap().pose;
        let there = pose.point(held);
        let pull = Pull {
            drag: 1,
            node: upper,
            point: held,
            from: bent.at.clone(),
            sight: Sight {
                from: [there[0], there[1], 500.0],
                direction: [0.0, 0.0, -1.0],
                pixel: 0.1,
            },
        };
        let mut stuck = motion.pull(&pull).unwrap();
        while stuck.end == StandEnd::Underway {
            let from = stuck.at.clone();
            stuck = motion
                .pull(&Pull {
                    from,
                    ..pull.clone()
                })
                .unwrap();
        }
        assert!(stuck.left > 1.0, "{stuck:?}");
        let from = stuck.at.clone();
        let way = motion
            .other_way(&Pull {
                from: from.clone(),
                ..pull
            })
            .unwrap();
        let last = way.last().unwrap();
        assert!(last.left < stuck.left / 10.0, "{last:?}");
        let ends = from.iter().flatten().zip(last.at.iter().flatten());
        let far = ends.map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
        let most = WAY_STEP[1].max(far / WAY_STEPS);
        let mut at = &from;
        for stand in &way {
            for (a, b) in at.iter().flatten().zip(stand.at.iter().flatten()) {
                assert!((a - b).abs() <= most + 1e-9, "{a} {b}");
            }
            at = &stand.at;
        }
    }

    /// A block on a rail with a socket in its panel, held by a nut, and a lid bolted onto it.
    const HARDWARE: &str = r#"
struct Seat { d: Length }
struct Panel { d: Length, t: Length }
fn up(x: Length, z: Length) -> Solid { return move(cylinder(3mm, 1mm, datum_z()), x, 0mm, z); }
fn along() -> Solid { return move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 1, 0, 90deg), 0mm, 100mm, 0mm); }
fn main() { process fdm; emit rig(4mm); }
fn rig(x: Length) -> Part {
    let base = move(box(10mm, 10mm, 4mm), 0mm, 100mm, -20mm); base.name = "base";
    let cut_hole = cut(box(80mm, 60mm, 30mm), move(cylinder(27.8mm, 40mm, datum_z()), 40mm, 30mm, -5mm));
    let block = move(cut_hole, -40mm, -30mm, 0mm); block.name = "block";
    rail(provide(base.a, Seat { d: 6mm }, along()), provide(block.a, Seat { d: 6.6mm }, along()), 0mm, 20mm, x);
    provide(block.hole, Panel { d: 27.8mm, t: 2mm }, move(cylinder(2mm, 1mm, datum_z()), 0mm, 0mm, 30mm));
    let socket = move(cylinder(27.5mm, 25mm, datum_z()), 0mm, 0mm, -25mm); socket.name = "socket";
    provide(socket.flange, Panel { d: 27.8mm, t: 2mm }, socket);
    let nut = cut(cylinder(34mm, 5mm, datum_z()), cylinder(27.8mm, 5mm, datum_z()));
    panel_mount(block.hole, socket.flange, nut);
    let lid = move(box(70mm, 10mm, 4mm), -35mm, -5mm, 40mm); lid.name = "lid";
    for at in [-30mm, 30mm] {
        bolt(provide(block.thread, Seat { d: 3mm }, up(at, 40mm)), provide(lid.eye, Seat { d: 3mm }, up(at, 40mm)),
             cap_screw(M3, 10), plain_washer(M3));
    }
    return assembly(base, block, socket, lid);
}
"#;

    // Value: protects=screws, washers and a panel nut go where the member goes that holds them;
    // fails_when=a piece of hardware stays behind.
    #[test]
    fn hardware_goes_with_the_member_that_holds_it() {
        let before = built_of(HARDWARE, BuildArgs::default());
        let motion = before.motion().unwrap();
        let machine = &motion.movable.machines[0];
        let stand = row_to(&motion, 0, 0, 12.0, &machine.home);
        let block = stand.moved.iter().find(|m| m.node == before.node("block"));
        let block = block.unwrap().pose;
        // The block, the socket, the lid, two screws, two washers and the nut: all but the base.
        assert_eq!(stand.moved.len(), 8, "{:?}", stand.moved);
        for moved in &stand.moved {
            assert_ne!(moved.node, before.node("base"));
            let apart = (moved.pose.turn.iter().zip(block.turn))
                .chain(moved.pose.shift.iter().zip(block.shift))
                .fold(0.0, |most: f64, (a, b)| most.max((a - b).abs()));
            assert!(apart < 1e-9, "node {}: {:?}", moved.node, moved.pose);
        }
    }
}
