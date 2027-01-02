//! The mechanism joints of a compile as somebody who moves them sees them: what each is called,
//! which number of the source sets its position, and positions given in place of the source's.
//!
//! Asked for with [`crate::pipeline::compile_loaded_with_joints`]; an ordinary compile does none
//! of this. A given position takes the place of the joint's `at` at the end of the evaluation, before
//! anything solves the machine, so every check sees it as if it stood in the source.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use serde::{Deserialize, Serialize};

use crate::assembly::{build_graph_for, member_display_names};
use crate::configure::parse_value;
use crate::diag::Diagnostic;
use crate::eval::{pose_outside_range, EmittedDeliverable, Position};
use crate::ir::{Design, MechKind};
use crate::mechanism::shown_value;
use crate::span::Span;
use crate::tune::{whole, TuneModel};
use crate::units::Dimension;

/// The name of a joint, which stays the same over an edit that leaves all of this alone.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct JointName {
    /// The emitted assembly that holds it, the first if several do.
    pub assembly: String,
    /// Which of the `emit`s of that name, counted from 1, and how many there are. With another
    /// one before it the number means another assembly, so a name of another count is no name.
    pub copy: u32,
    pub copies: u32,
    /// The two members it joins, as [`member_display_names`] names them, in the joint's order.
    pub members: [String; 2],
    /// Which of the joints between these two, counted from 1 in source order.
    pub number: u32,
    /// Whether it turns. A value holds a number without a dimension, so one given to a pivot must
    /// not reach the slide that has taken its place.
    pub angular: bool,
}

impl fmt::Display for JointName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let [a, b] = &self.members;
        write!(f, "the joint between `{a}` and `{b}`")?;
        if self.number > 1 {
            write!(f, " (number {})", self.number)?;
        }
        write!(f, " of `{}`", self.assembly)?;
        if self.copy > 1 {
            write!(f, " (number {})", self.copy)?;
        }
        Ok(())
    }
}

/// What a compile is told about one joint.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum JointValue {
    /// Its position as the source writes it: radians for a pivot or a flexure, else mm; for a
    /// `rail_along` the length along the path.
    Position(f64),
    /// The position the source gives is dropped: the joint is placed by the others.
    Released,
}

impl JointValue {
    /// The position somebody typed (`37deg`) for a joint whose positions are in `unit`, `mm` or
    /// `deg`.
    pub fn typed(text: &str, unit: &str) -> Result<JointValue, String> {
        let dim = match unit {
            "deg" => Dimension::Angle,
            _ => Dimension::Length,
        };
        parse_value("the position", text, dim).map(|q| JointValue::Position(q.value))
    }
}

/// Joint values by name. Written as a list of pairs, since a name is no text.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(
    from = "Vec<(JointName, JointValue)>",
    into = "Vec<(JointName, JointValue)>"
)]
pub struct JointValues(pub BTreeMap<JointName, JointValue>);

impl From<Vec<(JointName, JointValue)>> for JointValues {
    fn from(pairs: Vec<(JointName, JointValue)>) -> Self {
        JointValues(pairs.into_iter().collect())
    }
}

impl From<JointValues> for Vec<(JointName, JointValue)> {
    fn from(values: JointValues) -> Self {
        values.0.into_iter().collect()
    }
}

/// What made the number a joint's position is set to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SetBy {
    /// The source gives the joint no position.
    Nothing,
    /// A number written in the source that no parameter row stands for.
    Constant { at: Span },
    /// Computed from others; `text` is the formula as written.
    Formula { at: Span, text: String },
    /// A parameter, unchanged: `key` is its row in [`crate::tune`], `at` the expression that
    /// sets it now. `formula`: that computes it from others.
    Parameter {
        key: String,
        at: Span,
        formula: bool,
    },
}

/// Where one joint and its position stand in the source.
#[derive(Clone, Debug, PartialEq)]
pub struct JointSource {
    pub joint: Span,
    /// The position the source alone gives it, in the unit of [`crate::ir::MechJoint::at`].
    pub own: Option<f64>,
    /// The position argument in the joint's call, if it has one.
    pub position: Option<Span>,
    pub set_by: SetBy,
}

/// The joints of a compiled design.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JointReport {
    /// Every joint of an emitted assembly that has a position to set (no `rest`), with its index
    /// in the motion slots of [`Design::motion_ref`], assembly by assembly in connector order.
    pub names: Vec<(JointName, usize)>,
    /// Indexed by motion slot, as in [`Self::names`].
    pub sources: Vec<JointSource>,
    /// Names that were given a value and that the design does not have.
    pub gone: Vec<JointName>,
}

impl JointReport {
    /// The joints each parameter sets directly, which therefore move together.
    pub fn by_parameter(&self) -> BTreeMap<&str, Vec<usize>> {
        let mut out: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
        for (joint, source) in self.sources.iter().enumerate() {
            if let SetBy::Parameter { key, .. } = &source.set_by {
                out.entry(key).or_default().push(joint);
            }
        }
        out
    }
}

/// What a compile is asked about its joints.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JointRequest {
    /// The parameters of the design AS THE SOURCE HAS IT ([`crate::tune::discover`] before any
    /// value is put in), so that the keys are the ones the parameter panel uses.
    pub parameters: TuneModel,
    pub values: JointValues,
}

/// The names of the joints in the emitted assemblies of `design`, each joint once.
pub fn joint_names(design: &Design, emits: &[EmittedDeliverable]) -> Vec<(JointName, usize)> {
    let mut out = Vec::new();
    let mut named = BTreeSet::new();
    let mut copies: BTreeMap<&str, u32> = BTreeMap::new();
    let all = |name: &str| emits.iter().filter(|e| e.name == name).count() as u32;
    for emit in emits {
        let copy = copies.entry(&emit.name).or_default();
        *copy += 1;
        let Some(shape) = emit.shape else {
            continue;
        };
        let graph = build_graph_for(design, shape);
        let members = member_display_names(design, &graph);
        let mut numbers: BTreeMap<(usize, usize), u32> = BTreeMap::new();
        for edge in &graph.edges {
            let joint = design.connectors.get(edge.connector);
            let Some(joint) = joint.and_then(|c| c.kind.mech_joint()) else {
                continue;
            };
            let kind = design.mech_joints.get(joint).map(|j| j.kind);
            let Some(kind) = kind.filter(|kind| *kind != MechKind::Rest) else {
                continue;
            };
            let (Some(a), Some(b)) = (members.get(edge.a), members.get(edge.b)) else {
                continue;
            };
            let number = numbers.entry((edge.a, edge.b)).or_default();
            for slot in design.motion_slots(joint) {
                *number += 1;
                if !named.insert(slot) {
                    continue;
                }
                let name = JointName {
                    assembly: emit.name.clone(),
                    copy: *copy,
                    copies: all(&emit.name),
                    members: [a.clone(), b.clone()],
                    number: *number,
                    angular: kind.angular(design.motion_ref(slot).component),
                };
                out.push((name, slot));
            }
        }
    }
    out
}

pub(crate) struct Applied {
    pub report: JointReport,
    pub diagnostics: Vec<Diagnostic>,
}

/// Tell what the joints of `design` are and put the values of `request` into it.
pub(crate) fn apply(
    request: &JointRequest,
    design: &mut Design,
    emits: &[EmittedDeliverable],
    source: &str,
    positions: &[Option<Position>],
) -> Applied {
    let sources = (0..design.slot_count())
        .map(|i| {
            let motion = design.motion_ref(i);
            let joint = &design.mech_joints[motion.joint];
            let position = positions.get(i).copied().flatten();
            JointSource {
                joint: joint.span,
                own: joint.coordinate(motion.component).at,
                position: position.map(|p| p.argument),
                set_by: position.map_or(SetBy::Nothing, |p| set_by(p, source, &request.parameters)),
            }
        })
        .collect();
    let names = joint_names(design, emits);
    let by_name: BTreeMap<&JointName, usize> = names.iter().map(|(n, j)| (n, *j)).collect();
    let mut gone = Vec::new();
    let mut diagnostics = Vec::new();
    for (name, value) in &request.values.0 {
        let joint = by_name
            .get(name)
            .copied()
            .map(|slot| design.motion_ref(slot));
        // What the source writes for the pose the parts are drawn in.
        let drawn = joint.map_or(0.0, |m| shown_value(design, m.joint, 0.0));
        let Some((joint, component)) =
            joint.and_then(|m| Some((design.mech_joints.get_mut(m.joint)?, m.component)))
        else {
            gone.push(name.clone());
            continue;
        };
        let at = match *value {
            JointValue::Released => None,
            JointValue::Position(given) => {
                let at = given - drawn;
                let why = if !at.is_finite() {
                    Some(format!("the position given for {name} is no number"))
                } else {
                    // Said as the source writes it: a `rail_along`'s lengths along the path.
                    joint.coordinate(component).range.and_then(|(low, high)| {
                        pose_outside_range(
                            joint.kind,
                            component,
                            (low + drawn, high + drawn),
                            given,
                        )
                    })
                };
                if let Some(why) = why {
                    diagnostics.push(Diagnostic::error(why, joint.span).with_code("E0773"));
                    continue;
                }
                Some(at)
            }
        };
        let mut coordinates: Vec<_> = joint.coordinates().collect();
        if let Some(c) = coordinates.get_mut(component) {
            c.at = at;
        }
        joint.set_coordinates(&coordinates);
    }
    drop(by_name);
    Applied {
        report: JointReport {
            names,
            sources,
            gone,
        },
        diagnostics,
    }
}

fn set_by(position: Position, source: &str, parameters: &TuneModel) -> SetBy {
    let at = whole(source, position.written.at);
    if let Some(row) = parameters.rows.iter().find(|row| row.at == at) {
        return SetBy::Parameter {
            key: row.key.clone(),
            at,
            formula: row.arg.formula.is_some(),
        };
    }
    if position.written.constant {
        return SetBy::Constant { at };
    }
    let text = source.get(at.start..at.end).unwrap_or_default();
    SetBy::Formula {
        at,
        text: text.split_whitespace().collect::<Vec<_>>().join(" "),
    }
}

#[cfg(test)]
mod tests;
