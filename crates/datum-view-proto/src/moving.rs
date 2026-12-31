//! Moving parts by hand: what can be moved, one step of a drag, and the numbers after letting go.
//!
//! ```text
//!  tab                                   server and its motion child
//!  a scene is there ── Query::Movable ─► which parts move, with which rows ([`Movable`])
//!  the pointer moves ─ Query::Pull ────► one step ([`Stand`]). The next one only after the answer
//!  it rests ────────── Query::OtherWay ► a way to stand nearer, pose by pose ([`Answer::OtherWay`])
//!  a slider moves ──── Query::Move ────► the same step, with a row as the goal ([`Stand`])
//!  let go ──────────── Query::Settle ──► the numbers, and where a build puts the parts ([`Settled`])
//!                      ClientMsg::SetParams { pins, joints } ─► a normal build
//! ```
//!
//! All of them are [`Query`]s: they carry the generation they are about, the answer comes with the
//! same `request`, and [`ClientMsg::Cancel`] takes one back. That may be a build that is not the
//! newest any more: as long as a tab names its scene in [`ClientMsg::RefersTo`] its parts can be
//! moved.
//!
//! **Nobody keeps the state of a drag but the tab.** Every question brings the [`Coordinates`] it
//! starts from and every answer the ones it got to. The tab does not read them, it hands them back.
//! They belong to one [`Machine`] of one build: a drag begins with [`Machine::home`], or where the
//! last one ended while the same build is on screen.
//!
//! **Frames.** Everything is in the coordinates of the scene, mm. Where a part stands is a
//! [`crate::Pose`] seen from its place in the scene of that build, as when parts are pulled apart: a
//! body without one stands as the scene shows it. **Shapes** stay as the scene has them, but for the
//! coil springs ([`Stand::squeezed`]); what cannot be right is named ([`Stand::pale`]). **Values** of
//! rows are in the unit of their row, `mm` or `deg`.
//!
//! When a question fails: [`QueryError::TimeLimit`] — the step took too long, the drag goes on
//! from the last pose the tab has, with the next question; [`QueryError::StaleRef`] and
//! [`QueryError::NoScene`] — the build is gone, the drag ends; anything else — parts cannot be
//! moved in this build any more, and the text says why.
//!
//! [`Answer::OtherWay`]: crate::Answer::OtherWay
//! [`Query`]: crate::Query
//! [`ClientMsg::Cancel`]: crate::ClientMsg::Cancel
//! [`ClientMsg::RefersTo`]: crate::ClientMsg::RefersTo
//! [`QueryError::TimeLimit`]: crate::QueryError::TimeLimit
//! [`QueryError::StaleRef`]: crate::QueryError::StaleRef
//! [`QueryError::NoScene`]: crate::QueryError::NoScene

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::{Diagnostic, Moved, SourceRef, Squeezed};

/// The place of every joint of a machine. Only for handing back.
pub type Coordinates = Vec<Vec<f64>>;

/// The answer to [`crate::Query::Movable`]. It comes when the motion child is ready, some seconds
/// after the scene; until then nothing can be moved.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Movable {
    /// One for each of [`crate::Scene::assemblies`], in the same order.
    pub machines: Vec<Machine>,
}

/// What of one assembly can be moved.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Machine {
    /// Its group.
    pub assembly: u32,
    /// As it stands in the scene. Empty where nothing moves.
    #[serde(default)]
    pub home: Coordinates,
    /// The values that fix where everything is; none of them follows from the others. The numbers of
    /// rows in the other messages count through this list.
    #[serde(default)]
    pub rows: Vec<MachineRow>,
    /// Every part, bolt, washer and nut of it, ascending by node. The faces and edges the user points
    /// at belong to the nearest of these nodes above them.
    #[serde(default)]
    pub parts: Vec<PartMoves>,
    /// Every joint of it whose position can be set, whether or not it is a row. The server makes
    /// the joint rows of the panel from this ([`crate::Params::joints`]).
    #[serde(default)]
    pub joints: Vec<Joint>,
    /// Parent before child, with origins in the displayed build.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub glide: Vec<GlideLink>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GlideLink {
    pub parent: u32,
    pub node: u32,
    /// Joint origin in scene coordinates, mm.
    pub origin: [f64; 3],
    /// What it turns about there, seen from its parent: a unit vector in scene coordinates.
    #[serde(default)]
    pub axis: [f64; 3],
}

/// A value a drag changes and a slider sets.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MachineRow {
    pub of: RowOf,
    /// `mm` or `deg`.
    pub unit: String,
    /// In the pose the scene shows.
    pub value: f64,
    /// How far the joint can move; `None`: without an end. It can be wider than the range the
    /// design has with the present values: a design may narrow it to where it stands.
    pub range: Option<[f64; 2]>,
    /// `range` is that of the pose the parts are drawn in.
    #[serde(default)]
    pub drawn: bool,
    /// The joint it sets, as the source writes it: what stops a part is named with this line.
    pub source: Option<SourceRef>,
}

/// Which row of the panel it is.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "row", rename_all = "snake_case")]
pub enum RowOf {
    /// [`crate::ParamRow::name`]
    Parameter { name: String },
    /// [`Joint::name`]
    Joint { name: String },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PartMoves {
    pub node: u32,
    pub moves: Moves,
}

/// What a part does when it is pulled.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "moves", rename_all = "snake_case")]
pub enum Moves {
    /// It moves, and these rows change ([`Machine::rows`]).
    With {
        rows: Vec<u32>,
    },
    /// It is only set down on another part, so it has no way of its own.
    SetDown,
    Fixed,
}

/// A joint and all that the source says about its position. The position of one that is no parameter
/// has no name in the language: here it has a row of its own, in the panel alone.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Joint {
    /// Unique in the design, and what a value for it is sent under: ``the joint between `arm` and
    /// `wrist` of `robot` ``. For people too.
    pub name: String,
    /// The emitted assembly, which of the `emit`s of that name, from 1, and how many there are.
    /// With another number of them the same name can mean another assembly.
    pub assembly: String,
    #[serde(default = "first")]
    pub copy: u32,
    #[serde(default = "first")]
    pub copies: u32,
    /// The two parts it joins, and which of the joints between them it is, from 1.
    pub members: [String; 2],
    #[serde(default = "first")]
    pub number: u32,
    /// Where the joint is written.
    pub source: Option<SourceRef>,
    /// The expression that gives its position; `None`: the source gives none.
    pub position: Option<SourceRef>,
    /// What that comes to, in `unit`.
    pub own: Option<f64>,
    /// That expression, where it is a formula: a tried value replaces it.
    pub formula: Option<String>,
    /// `mm` or `deg`.
    pub unit: String,
    /// The joint has no range in the source. A pivot needs one to hold a position, so whoever
    /// writes the value into the source has to write a range too.
    #[serde(default)]
    pub unranged: bool,
}

fn first() -> u32 {
    1
}

/// [`crate::Query::Pull`]: bring the point where a part is held nearer to the line of sight. Also
/// [`crate::Query::OtherWay`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pull {
    /// The tab counts its drags; all questions of one have the same number. Only for the log.
    pub drag: u64,
    /// The part that is held, one of [`Machine::parts`].
    pub node: u32,
    /// The point it is held at, AS THE SCENE HAS THE PART: of a point `p` on the screen on a part that
    /// stands at `pose` it is `pose.inverse().point(p)`. The same during the whole drag.
    pub point: [f64; 3],
    /// Where everything is now: what the last answer said.
    pub from: Coordinates,
    pub sight: Sight,
}

/// What a pointer on a screen gives: a line, and no point.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Sight {
    /// A point on it.
    pub from: [f64; 3],
    /// Into the screen; its length does not matter.
    pub direction: [f64; 3],
    /// How long a pixel is where the part is held, mm: nearer than a fraction of it counts as
    /// reached.
    pub pixel: f64,
}

/// [`crate::Query::Move`]: bring a row to a value, every other row stays where it is.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MoveRow {
    /// [`Pull::drag`]
    pub drag: u64,
    /// [`Machine::assembly`]
    pub assembly: u32,
    /// Into [`Machine::rows`].
    pub row: u32,
    /// In the unit of the row. Beyond its range it goes to the end.
    pub value: f64,
    pub from: Coordinates,
}

/// Where everything stands after a step: the answer to [`crate::Query::Pull`] and
/// [`crate::Query::Move`] ([`crate::Answer::Stand`]).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Stand {
    /// For the next question.
    pub at: Coordinates,
    /// Ascending by node, of this machine alone: a part that is not here stands where the scene
    /// has it, also when an earlier answer had moved it.
    pub moved: Vec<Moved>,
    /// The coil springs of it that are not as long as in the scene, ascending by node. Where they
    /// stand is in `moved`.
    #[serde(default)]
    pub squeezed: Vec<Squeezed>,
    /// The parts and springs of it that have another shape in this pose than in the scene, which
    /// only a build can show, ascending: a string that is laid round a pulley, a leaf spring that is
    /// bent. Until the child knows which parts these are, all that only stand there belong to them.
    #[serde(default)]
    pub pale: Vec<u32>,
    /// How far each of [`Machine::glide`] has turned about its axis since the scene, in the same
    /// order: rad, right-handed, seen from its parent. A [`crate::Pose`] says where a part stands and
    /// not how it got there: three turns and a half are half a turn to it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub turns: Vec<f64>,
    /// The value of every row, in its unit.
    pub values: Vec<f64>,
    /// How far it is still away: the point from the line of sight in mm, a row from its value in
    /// the unit of the row.
    pub left: f64,
    pub end: StandEnd,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "end", rename_all = "snake_case")]
pub enum StandEnd {
    /// It is there.
    Reached,
    /// The same question from here comes nearer: ask on, also when the pointer rests.
    Underway,
    /// Nothing comes nearer: do not ask again before the pointer moves. For a [`Pull`] with more
    /// than [`Sight::pixel`] `left`, [`crate::Query::OtherWay`] may know better once the pointer
    /// has rested for 0.3 s.
    Stopped {
        /// What is at the end of its range and holds it back. Empty: nothing in particular, the
        /// point is out of reach.
        by: Vec<Limit>,
    },
}

/// A joint at the end of its range.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Limit {
    /// The row whose joint it is. `None`: a joint that follows the rows.
    pub row: Option<u32>,
    /// For people: `hub`, or ``the joint between `arm` and `wrist` ``.
    pub name: String,
    /// The end it is at.
    pub value: f64,
    /// `mm` or `deg`.
    pub unit: String,
    /// The joint in the source.
    pub source: Option<SourceRef>,
}

/// [`crate::Query::Settle`]: the numbers for the pose somebody has let go in.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Settle {
    /// [`Pull::drag`]
    pub drag: u64,
    /// [`Machine::assembly`]
    pub assembly: u32,
    /// Where everything was when this drag began: the `from` of its first question. Of a drag
    /// whose question was taken back, that of the one before. What stands the same in both has
    /// not been moved by hand.
    pub from: Coordinates,
    /// What the last answer said.
    pub at: Coordinates,
    /// The rows somebody has set to a number and where that puts them, into [`Machine::rows`]:
    /// one that got there is built with that number, not with the one the pose is rounded to, if
    /// its range and the loops allow it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub typed: Vec<(u32, f64)>,
}

/// The answer to [`Settle`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "settled", rename_all = "snake_case")]
pub enum Settled {
    /// The drag has moved nothing: it stands as at [`Settle::from`]. There is nothing to send.
    Unchanged,
    /// Send them with [`crate::ClientMsg::SetParams`], not `live`, and show the parts at `stands`
    /// until the scene of that build is there.
    ///
    /// These are the values this drag has moved, and no others: what an earlier one has set, or
    /// another tab, stays as the server has it. `None`: it was brought back to where the scene
    /// has it, and the source says again what it is.
    Numbers {
        /// By [`crate::ParamRow::name`], as typed (`4.64mm`). To be put over the pins the tab
        /// has.
        pins: BTreeMap<String, Option<String>>,
        /// By [`Joint::name`].
        joints: BTreeMap<String, Option<JointPin>>,
        /// Joints that have not moved, but that nothing in the source holds while others of their
        /// loop move. To be sent like the others, with what the page takes them to be given
        /// ([`JointEdit::still`]), but for one that has been given another position than `stands`
        /// has.
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        still: BTreeMap<String, Option<JointPin>>,
        /// Where a build with these numbers, and those of the drags before, puts everything, and
        /// the values it gives.
        stands: Box<Stand>,
        /// These numbers put the linkage on its other side: it was dragged past a dead point, and
        /// nothing in the source can say so. The parts then go where `stands` has them, with a
        /// message.
        other_side: bool,
    },
    /// The design does not build with the numbers of this pose. The parts go back to where the scene
    /// has them.
    Refused { diagnostics: Vec<Diagnostic> },
}

/// What a joint is given in place of what the source says.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointPin {
    /// Its position, as typed (`37deg`).
    Position(String),
    /// The position in the source does not count: the joint stands where the others put it. For one
    /// that moved and is no row, because its own number would contradict theirs.
    Released,
}

/// In [`crate::ClientMsg::SetParams`]: a joint value the user has set or taken back.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct JointEdit {
    /// `None`: what the source says counts again.
    pub to: Option<JointPin>,
    /// The build on screen when it was done. After an edit of the source the same name can be that
    /// of a joint in another assembly; then it is not taken, and the user is told.
    pub built: u64,
    /// Of a joint that has not moved and is only held where it is ([`Settled::Numbers`]). When the
    /// server has another value for it by now, that one stays, and the user is told.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub still: Option<Still>,
}

/// What a page takes a joint to be given that it leaves alone.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Still {
    /// `None`: what the source says.
    pub pin: Option<JointPin>,
}

/// A row of the panel for a joint: a second list beside the parameters.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointRow {
    pub joint: Joint,
    /// Its position in the build on screen, in [`Joint::unit`].
    pub value: Option<f64>,
    /// The user's value.
    pub pin: Option<JointPin>,
    /// A slider's ends: the range of the joint.
    pub range: Option<[f64; 2]>,
    /// Why the value was refused.
    pub error: Option<String>,
}

/// A joint value the user tried. Like [`crate::ParamChange`] it holds everything there is to say.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointChange {
    pub joint: Joint,
    pub to: JointPin,
}
