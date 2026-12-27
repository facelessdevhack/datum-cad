//! The second list of the parameter panel: the joints whose position no parameter sets, and the
//! positions the user gives them. They are no parameters: they have no name in the language, and no
//! wrapper holds them.
//!
//! Which joints there are is known only when the parts of a build can be moved
//! ([`Movable`]), some time after it is on screen.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::joints::{JointName, JointValue, JointValues};
use datum_view_proto::{
    Joint, JointChange, JointEdit, JointPin, JointRow, Movable, ParamChange, RowOf,
};

use super::handle::NotTaken;
use crate::display::protocol::JointOwn;

/// What is given to joints, by [`Joint::name`].
pub(super) type JointPins = BTreeMap<String, Held>;

/// A joint and what the user has given it in place of what the source says.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Held {
    joint: Joint,
    pin: JointPin,
    value: JointValue,
}

impl Held {
    pub fn is_one_of(&self, names: &[JointName]) -> bool {
        names.contains(&name_of(&self.joint))
    }
}

/// What [`JointPanel::set`] changed, to take it back.
pub(super) struct Undo {
    pins: JointPins,
    refused: BTreeMap<String, (JointPin, String)>,
    received: BTreeSet<String>,
    given: JointPins,
}

/// What somebody has done to the joints of the panel.
pub(super) enum JointEdits {
    /// By [`Joint::name`]; all others stay.
    Of(BTreeMap<String, JointEdit>),
    /// None is given anything any more.
    Dropped,
}

impl Default for JointEdits {
    fn default() -> Self {
        JointEdits::Of(BTreeMap::new())
    }
}

/// A joint of the last build whose parts could be moved.
struct Known {
    joint: Joint,
    /// The build since which its name means it.
    since: u64,
    /// Of one that has a row of its own.
    row: Option<Row>,
}

struct Row {
    value: f64,
    range: Option<[f64; 2]>,
}

#[derive(Default)]
pub(super) struct JointPanel {
    /// In the order of the source.
    known: Vec<Known>,
    /// The ranges of the joints that parameters set, by parameter.
    ranges: BTreeMap<String, [f64; 2]>,
    /// What every build uses.
    pins: JointPins,
    /// What was typed last and refused, and why.
    refused: BTreeMap<String, (JointPin, String)>,
    /// The pins the agent has in a message.
    received: BTreeSet<String>,
    /// Those the agent had got before it showed its source, to be held against it.
    given: JointPins,
    /// What the source gives the joints, of the last good build that was asked.
    says: Option<Vec<JointOwn>>,
}

impl JointPanel {
    /// Whether there is nothing to try.
    pub fn is_empty(&self) -> bool {
        self.pins.is_empty() && self.known.iter().all(|known| known.row.is_none())
    }

    /// Those in force.
    pub fn pins(&self) -> &JointPins {
        &self.pins
    }

    /// The range of the joint a parameter sets.
    pub fn range(&self, parameter: &str) -> Option<[f64; 2]> {
        self.ranges.get(parameter).copied()
    }

    fn find(&self, name: &str) -> Option<&Known> {
        self.known.iter().find(|known| known.joint.name == name)
    }

    /// Of these edits the ones that are meant for no joint of the build on screen, as sentences.
    pub fn late(&self, edits: &JointEdits) -> Vec<String> {
        let JointEdits::Of(edits) = edits else {
            return Vec::new();
        };
        let why = |(name, edit): (&String, &JointEdit)| match self.find(name) {
            None if edit.to.is_none() => None,
            None => Some(format!("nothing in the design is called {name}")),
            Some(known) if edit.built < known.since => Some(other_joint(name)),
            Some(known) if self.is_overtaken(&known.joint, edit) => Some(format!(
                "{name} has got another value meanwhile, which stays"
            )),
            Some(_) => None,
        };
        edits.iter().filter_map(why).collect()
    }

    /// Whether an edit only holds a joint where it was that somebody has given something else, or
    /// taken it back, since the page heard of it.
    fn is_overtaken(&self, joint: &Joint, edit: &JointEdit) -> bool {
        let Some(still) = &edit.still else {
            return false;
        };
        let counts = |pin: Option<&JointPin>| {
            let value = pin.and_then(|pin| value_of(joint, pin).ok());
            value.filter(|value| !without_effect(joint, *value))
        };
        counts(self.typed(&joint.name)) != counts(still.pin.as_ref())
    }

    /// `Err`: why some of them are refused. Then none is taken, and the rows of those show what
    /// was typed, if it is not a `pose`, which nobody has typed.
    pub fn set(&mut self, edits: &JointEdits, pose: bool) -> Result<Undo, String> {
        let before = Undo {
            pins: self.pins.clone(),
            refused: self.refused.clone(),
            received: self.received.clone(),
            given: self.given.clone(),
        };
        let edits = match edits {
            JointEdits::Of(edits) => edits,
            JointEdits::Dropped => {
                self.pins.clear();
                self.refused.clear();
                self.received.clear();
                self.given.clear();
                return Ok(before);
            }
        };
        for (name, edit) in edits {
            let known = self
                .find(name)
                .map(|known| (known.since, known.joint.clone()));
            // Meant for a joint that had the name before: told by `late`.
            let late = |(since, joint): &(u64, Joint)| {
                edit.built < *since || self.is_overtaken(joint, edit)
            };
            if known.as_ref().is_some_and(late) {
                continue;
            }
            // They went on: it is not what the agent got that they want now.
            self.given.remove(name);
            let joint = match known {
                Some((_, joint)) => joint,
                // Told by `late`.
                None if edit.to.is_some() => continue,
                None => {
                    self.drop_pin(name);
                    continue;
                }
            };
            let value = edit.to.as_ref().map(|pin| value_of(&joint, pin));
            match (value, &edit.to) {
                (Some(Err(why)), Some(pin)) => {
                    self.refused.insert(name.clone(), (pin.clone(), why));
                }
                (Some(Ok(value)), Some(pin)) if !without_effect(&joint, value) => {
                    let pin = pin.clone();
                    self.refused.remove(name);
                    let held = Held { joint, pin, value };
                    let old = self.pins.insert(name.clone(), held);
                    if old.map(|old| old.value) != Some(value) {
                        self.received.remove(name);
                    }
                }
                _ => self.drop_pin(name),
            }
        }
        // (Those of this change alone: a refused one stands in its row until it is typed anew.)
        let why = edits.keys().filter_map(|name| self.refused.get(name));
        let why: Vec<_> = why.map(|(_, why)| why.clone()).collect();
        if why.is_empty() {
            return Ok(before);
        }
        let why = why.join("; ");
        let refused = self.refused.clone();
        self.undo(before);
        if !pose {
            self.refused = refused;
        }
        Err(why)
    }

    /// The rest of the change was refused.
    pub fn undo(&mut self, before: Undo) {
        (self.pins, self.received, self.given) = (before.pins, before.received, before.given);
        self.refused = before.refused;
    }

    /// Whether one of these edits was refused with the rest and its row does not say so.
    pub fn unsaid(&self, edits: &JointEdits) -> bool {
        let JointEdits::Of(edits) = edits else {
            return false;
        };
        !edits.keys().all(|name| self.refused.contains_key(name))
    }

    fn drop_pin(&mut self, name: &str) {
        self.pins.remove(name);
        self.refused.remove(name);
        self.received.remove(name);
    }

    /// A build without these joints is on screen. Returned is what the user has to hear.
    pub fn gone(&mut self, gone: &[JointName]) -> Vec<String> {
        let mut why = Vec::new();
        for name in gone {
            let one = std::slice::from_ref(name);
            let held = self.pins.iter().find(|(_, held)| held.is_one_of(one));
            if let Some(name) = held.map(|(name, _)| name.clone()) {
                self.drop_pin(&name);
                why.push(other_joint(&name));
            }
        }
        why
    }

    /// The parts of build `generation` can be moved.
    pub fn movable(&mut self, movable: &Movable, generation: u64) {
        let before = std::mem::take(&mut self.known);
        self.ranges.clear();
        for machine in &movable.machines {
            for row in &machine.rows {
                if let (RowOf::Parameter { name }, Some(range)) = (&row.of, row.range) {
                    self.ranges.insert(name.clone(), range);
                }
            }
            self.known.extend(machine.joints.iter().map(|joint| {
                let row = machine
                    .rows
                    .iter()
                    .find(|row| matches!(&row.of, RowOf::Joint { name } if *name == joint.name));
                let same = |old: &&Known| name_of(&old.joint) == name_of(joint);
                Known {
                    joint: joint.clone(),
                    since: before.iter().find(same).map_or(generation, |old| old.since),
                    row: row.map(|row| Row {
                        value: row.value,
                        range: row.range,
                    }),
                }
            }));
        }
        // The lines may be others now, and the source may have the value itself.
        for known in &self.known {
            let name = &known.joint.name;
            // One of another joint of this name stays as it is: the build says that it is gone.
            let held = self.pins.get_mut(name);
            let Some(held) = held.filter(|held| name_of(&held.joint) == name_of(&known.joint))
            else {
                continue;
            };
            held.joint = known.joint.clone();
            if without_effect(&known.joint, held.value) {
                self.pins.remove(name);
                self.received.remove(name);
            }
        }
    }

    /// The agent has got these values, or its client has thrown the answer away that held them.
    pub fn received(&mut self, changes: &[JointChange], arrived: bool) {
        for change in changes {
            let name = &change.joint.name;
            if !arrived {
                self.received.remove(name);
            } else if self
                .pins
                .get(name)
                .is_some_and(|held| held.pin == change.to)
            {
                self.received.insert(name.clone());
            }
        }
    }

    /// The agent shows its source: from here on that is the truth about the values it has got.
    pub fn agent_shows(&mut self) {
        self.says = None;
        for name in std::mem::take(&mut self.received) {
            if let Some(held) = self.pins.remove(&name) {
                self.given.insert(name, held);
            }
        }
    }

    /// Whether a build has to say what the source gives the joints.
    pub fn waits_for_source(&self) -> bool {
        !self.given.is_empty()
    }

    pub fn source_says(&mut self, joints: Option<&[JointOwn]>) {
        if let Some(joints) = joints {
            self.says = Some(joints.to_vec());
        }
    }

    /// The positions the agent had got that the source does not have now. Said once.
    pub fn not_taken(&mut self) -> Vec<NotTaken> {
        let Some(says) = self.says.take() else {
            return Vec::new();
        };
        let missing = |(name, held): (String, Held)| {
            let wanted = name_of(&held.joint);
            let now = says.iter().find(|joint| joint.name == wanted);
            let has_it = now.is_some_and(|now| match (held.value, now.position) {
                (JointValue::Released, at) => at.is_none(),
                (JointValue::Position(to), Some(at)) => (to - at).abs() <= 1e-9 * at.abs().max(1.0),
                (JointValue::Position(_), None) => false,
            });
            let has = |now: &JointOwn| {
                let at = now.position?;
                Some(match now.angular {
                    true => spelled(at.to_degrees(), "deg"),
                    false => spelled(at, "mm"),
                })
            };
            (!has_it).then(|| NotTaken {
                gone: now.is_none(),
                has: now.and_then(has),
                source: now.and_then(|now| now.source.clone()),
                name,
                wanted: match held.pin {
                    JointPin::Position(text) => text,
                    JointPin::Released => "released".to_string(),
                },
            })
        };
        let given = std::mem::take(&mut self.given);
        given.into_iter().filter_map(missing).collect()
    }

    pub fn wire(&self) -> Vec<JointRow> {
        let known = self.known.iter();
        let shown = known.filter(|k| k.row.is_some() || self.typed(&k.joint.name).is_some());
        let rows = shown.map(|known| {
            let name = &known.joint.name;
            let (range, value) =
                (known.row.as_ref()).map_or((None, None), |row| (row.range, Some(row.value)));
            JointRow {
                joint: known.joint.clone(),
                value,
                pin: self.typed(name).cloned(),
                range,
                error: self.refused.get(name).map(|(_, why)| why.clone()),
            }
        });
        rows.collect()
    }

    fn typed(&self, name: &str) -> Option<&JointPin> {
        let refused = self.refused.get(name).map(|(pin, _)| pin);
        refused.or_else(|| self.pins.get(name).map(|held| &held.pin))
    }
}

/// For a build.
pub(super) fn values(pins: &JointPins) -> JointValues {
    let values = pins.values().map(|held| (name_of(&held.joint), held.value));
    values.collect::<Vec<_>>().into()
}

/// What `pins` change, for the lists of values that were tried.
pub(super) fn changes(pins: &JointPins) -> Vec<ParamChange> {
    let one = |(name, held): (&String, &Held)| ParamChange {
        name: name.clone(),
        source: (held.joint.position.as_ref().or(held.joint.source.as_ref())).cloned(),
        from: held.joint.own.map(|own| spelled(own, &held.joint.unit)),
        to: match &held.pin {
            JointPin::Position(text) => text.clone(),
            JointPin::Released => "released".to_string(),
        },
        formula: held.joint.formula.clone(),
    };
    pins.iter().map(one).collect()
}

/// A position without the noise of the conversion.
pub(crate) fn spelled(value: f64, unit: &str) -> String {
    format!("{}{unit}", (value * 1e9).round() / 1e9)
}

fn name_of(joint: &Joint) -> JointName {
    JointName {
        assembly: joint.assembly.clone(),
        copy: joint.copy,
        copies: joint.copies,
        members: joint.members.clone(),
        number: joint.number,
        angular: joint.unit == "deg",
    }
}

/// `Err`: why it is none.
fn value_of(joint: &Joint, pin: &JointPin) -> Result<JointValue, String> {
    match pin {
        JointPin::Released => Ok(JointValue::Released),
        JointPin::Position(text) => JointValue::typed(text, &joint.unit),
    }
}

/// Whether the source has it as it is. A position in the place of a formula stays also where both
/// come to the same: the formula would follow the others.
fn without_effect(joint: &Joint, value: JointValue) -> bool {
    match value {
        JointValue::Released => joint.position.is_none(),
        JointValue::Position(value) => {
            let own = joint.own.map(|own| match joint.unit.as_str() {
                "deg" => own.to_radians(),
                _ => own,
            });
            joint.formula.is_none() && own.is_some_and(|own| (own - value).abs() <= 1e-9)
        }
    }
}

/// Why nothing is held for `name` any more.
fn other_joint(name: &str) -> String {
    format!("the source has other joints now; the position given for {name} is dropped")
}

/// The joints as a tab gives them and a build gets them, for the test of random drags
/// (`display/motion/drags.rs`).
#[cfg(test)]
#[derive(Default)]
pub(crate) struct Tried(JointPanel);

#[cfg(test)]
impl Tried {
    pub fn movable(&mut self, movable: &Movable, generation: u64) {
        self.0.movable(movable, generation);
    }

    /// `None`: what the source says counts again.
    pub fn give(&mut self, pins: &BTreeMap<String, Option<JointPin>>, built: u64) {
        let edit = |(name, pin): (&String, &Option<JointPin>)| {
            let to = pin.clone();
            (
                name.clone(),
                JointEdit {
                    to,
                    built,
                    still: None,
                },
            )
        };
        let edits = JointEdits::Of(pins.iter().map(edit).collect());
        assert_eq!(self.0.late(&edits), Vec::<String>::new());
        self.0.set(&edits, false).unwrap();
    }

    pub fn for_build(&self) -> JointValues {
        values(self.0.pins())
    }
}
