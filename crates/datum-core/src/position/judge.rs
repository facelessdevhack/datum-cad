//! The requirements about the place of a part, judged: in each emitted assembly that holds the
//! places, at the drive positions that are stated or over the whole motion.
//!
//! A limit counts as kept up to [`BAND`] beyond it, and as broken only where a solved position is
//! farther out.

use super::chain::Machine;
use super::{measure, measure::Solved, Bound, Extent, Found, Place, Stop, Travel, Way, Why, BAND};
use crate::assembly::{build_graph, AssemblyGraph};
use crate::diag::Diagnostic;
use crate::discharge::{indeterminate_obligation, ObligationResult, Status};
use crate::ir::{
    CompareOp, ConnectorKind, Design, DriveAt, Metric, ObligationPredicate, PositionSpec, ShapeId,
};
use crate::motion_check::drives::{motions, Motion};
use crate::motion_check::Shown;
use crate::seating::Owner;
use crate::stack_height::NO_PLACE;
use std::collections::BTreeMap;

/// The most positions solved for one requirement in one assembly over one drive.
const WORK: usize = 4000;

const RIGID: &str = "no joint is between the two places, so this says nothing about the motion";

fn no_frame(name: &str, why: &str) -> String {
    format!(
        "`{name}` has no place of its own on the finished part: {why}. Make it with `provide` on \
         the finished part"
    )
}

/// What a requirement comes to in one assembly.
struct Told {
    status: Status,
    value: Option<f64>,
    /// As in [`Found`].
    bound: Option<f64>,
    at: Held,
    over: Option<(usize, (f64, f64))>,
    detail: String,
}

impl Told {
    fn open(detail: impl Into<String>) -> Told {
        Told {
            status: Status::Indeterminate,
            value: None,
            bound: None,
            at: Held::new(),
            over: None,
            detail: detail.into(),
        }
    }
}

/// An emitted assembly, and what moves in it.
struct Assembly<'d> {
    /// Which `emit` of the program it is ([`Design::emit_numbers`]).
    emit: usize,
    design: std::borrow::Cow<'d, Design>,
    graph: AssemblyGraph,
    motions: Vec<Motion>,
    /// The members whose place is not known ([`crate::stack_height`]).
    open: std::collections::BTreeSet<usize>,
}

fn assemblies<'d>(design: &'d Design, roots: &[ShapeId]) -> Vec<Assembly<'d>> {
    let mut all: Vec<(usize, Option<ShapeId>)> = Vec::new();
    for (i, r) in roots.iter().enumerate() {
        if !all.iter().any(|a| a.1 == Some(*r)) {
            let emit = design.emit_numbers.get(r).copied();
            all.push((emit.unwrap_or(i + 1), Some(*r)));
        }
    }
    if all.is_empty() {
        all.push((1, None));
    }
    let of = |(emit, root)| {
        let design = crate::joint::scoped_design(design, root);
        let graph = build_graph(&design);
        let motions = motions(&design, &graph);
        let open = crate::stack_height::unplaced(&design, &graph);
        Assembly {
            emit,
            design,
            graph,
            motions,
            open,
        }
    };
    all.into_iter().map(of).collect()
}

/// Why a drive position does not fit the joints: a code and what to say.
type Wrong = (&'static str, String);

/// Why a marker is no place in an assembly.
enum NoPlace {
    /// It is not in it.
    Missing,
    /// It belongs to no single part.
    Shared,
    /// What is done to the part after the marker was put on leaves it no frame.
    Changed(String),
}

impl NoPlace {
    /// Which one decides where several places are none: an assembly without one of them says nothing
    /// about the others.
    fn rank(&self) -> u8 {
        match self {
            NoPlace::Missing => 0,
            NoPlace::Shared => 1,
            NoPlace::Changed(_) => 2,
        }
    }
}

/// Why two places give no direction.
enum NoLine {
    /// The source is wrong.
    Wrong(String),
    Open(String),
}

/// The joints that stand still, and where.
type Held = Vec<(usize, f64)>;

impl Assembly<'_> {
    fn owner(&self, interface: usize) -> Owner {
        let shape = self.graph.shape_of(&self.design, interface);
        let of = crate::seating::owners(&self.design, &self.graph, &[shape]);
        of.first().copied().unwrap_or(Owner::Missing)
    }

    fn place(&self, interface: usize) -> Result<Place, NoPlace> {
        let member = match self.owner(interface) {
            Owner::Missing => return Err(NoPlace::Missing),
            Owner::Member(m) => m,
            _ => return Err(NoPlace::Shared),
        };
        let part = self.graph.parts.get(member).ok_or(NoPlace::Missing)?;
        match crate::assembly::interface_member_frame(&self.design, interface, part.shape) {
            Ok(Some(frame)) => Ok(Place { member, frame }),
            Ok(None) => Err(NoPlace::Shared),
            Err(why) => Err(NoPlace::Changed(why)),
        }
    }

    /// The faces of a joint as the reports name them.
    fn sides(&self, slot: usize) -> String {
        let j = self.design.motion_ref(slot).joint;
        let on = |i: usize| self.design.interfaces.get(i).map(|i| i.face.name.as_str());
        let of = self.graph.edges.iter().find_map(|e| {
            let c = self.design.connectors.get(e.connector)?;
            (c.kind.mech_joint() == Some(j)).then(|| Some((on(c.a)?, on(c.b)?)))?
        });
        let form = self
            .design
            .mech_joints
            .get(j)
            .map_or("joint", |m| m.kind.form());
        // (The side of a path has a name of its own only inside.)
        let path = self
            .design
            .mech_joints
            .get(j)
            .and_then(|m| m.kind.path())
            .is_some();
        match of {
            Some((_, b)) if path => format!("{form} #{j} (`{b}`)"),
            Some((a, b)) => format!("{form} #{j} (`{a}` / `{b}`)"),
            None => format!("{form} #{j}"),
        }
    }

    fn at(&self, j: usize, q: f64) -> String {
        format!(
            "{} at {}",
            self.sides(j),
            Shown::of(&self.design, j).text(q)
        )
    }

    /// The joint of a drive position, `None` where a side of it is not in this assembly.
    fn joint(&self, at: &DriveAt) -> Result<Option<usize>, Wrong> {
        let [a, b] = at.sides;
        let mut turned = false;
        for e in &self.graph.edges {
            let Some(c) = self.design.connectors.get(e.connector) else {
                continue;
            };
            let Some(j) = c.kind.mech_joint() else {
                continue;
            };
            if (c.a, c.b) == (a, b) {
                return self.fits(j, at).map(|()| Some(j));
            }
            turned |= (c.a, c.b) == (b, a);
        }
        if turned {
            let says =
                "these two sides stand the other way round in the line of their joint: write \
                        them in its order. The value is how far the second side has moved against \
                        the first, positive along (of a pivot: about) the +Z of their frames, 0 as \
                        drawn";
            return Err(("E0788", says.into()));
        }
        if [a, b].iter().any(|&i| self.owner(i) == Owner::Missing) {
            return Ok(None);
        }
        let says = "these are not the two sides of a joint: name what `provide(...)` returned for \
                    each side of the `pivot`, `rail` or `slide` that is driven";
        Err(("E0788", says.into()))
    }

    fn fits(&self, j: usize, at: &DriveAt) -> Result<(), Wrong> {
        use crate::units::Dimension;
        let joint = &self.design.mech_joints[j];
        let turns = joint.kind.is_angular();
        let dim = if turns {
            Dimension::Angle
        } else {
            Dimension::Length
        };
        let name = self.sides(j);
        let Some((lo, hi)) = joint.range.filter(|_| !joint.kind.table().support) else {
            let says = match joint.kind.table() {
                table if table.axial_turn() => "give it a range (a full turn: `0deg, 360deg`)",
                table if table.support => "a part that rests is not driven",
                _ => "give it a range",
            };
            return Err(("E0788", format!("{name} has no range: {says}")));
        };
        if at.value.dim != dim {
            let says = match turns {
                true => "turns: its position is an Angle",
                false => "slides: its position is a Length",
            };
            return Err(("E0788", format!("{name} {says}")));
        }
        let (v, shown) = (self.coordinate(j, at), Shown::of(&self.design, j));
        if !(v >= lo - 1e-9 && v <= hi + 1e-9) {
            let text = |q: f64| shown.text(q);
            return Err((
                "E0789",
                format!(
                    "{name} never gets to {}: its range is {} to {}",
                    text(v),
                    text(lo),
                    text(hi)
                ),
            ));
        }
        Ok(())
    }

    /// The value of a drive position in the coordinate of joint `j`, which is 0 as drawn. (Along a
    /// path the source counts the arc length.)
    fn coordinate(&self, j: usize, at: &DriveAt) -> f64 {
        at.value.value - crate::mechanism::shown_value(&self.design, j, 0.0)
    }

    /// The joint whose drive takes `j` along: its position is the one to state.
    fn follows(&self, j: usize) -> Option<usize> {
        let stated = |&k: &usize| self.design.motion_coordinate(k).at.is_some();
        let own = |m: &&Motion| m.joints.contains(&j);
        if self.motions.iter().any(|m| m.drives.contains(&j)) {
            return None;
        }
        let of = self.motions.iter().find(own)?;
        of.drives.iter().copied().find(stated)
    }

    /// The stated drive positions. `Ok(None)`: one of the joints is not in this assembly.
    fn stated(&self, spec: &PositionSpec) -> Result<Option<Held>, (Wrong, DriveAt)> {
        let mut held = Held::new();
        for at in &spec.at {
            let Some(j) = self.joint(at).map_err(|w| (w, *at))? else {
                return Ok(None);
            };
            if held.iter().any(|h| h.0 == j) {
                let says = format!("{} is given two positions", self.sides(j));
                return Err((("E0788", says), *at));
            }
            if let Some(k) = self.follows(j) {
                let says = format!(
                    "{} follows {}: state the position of that one",
                    self.sides(j),
                    self.sides(k)
                );
                return Err((("E0788", says), *at));
            }
            held.push((j, self.coordinate(j, at)));
        }
        Ok(Some(held))
    }

    /// The direction from one place to another that is fixed to it, in the frame of the first.
    fn line(&self, spec: &PositionSpec, from: Place, to: Place) -> Result<[f64; 3], NoLine> {
        let machine = Machine::new(&self.design, &self.graph, Vec::new())
            .map_err(|why| NoLine::Open(self.why(why)))?;
        let [a, b] = [0, 1].map(|i| spec.name(i));
        match machine.line(&from, &to) {
            Ok(Some(line)) => Ok(line),
            Ok(None) => Err(NoLine::Wrong(format!(
                "`{a}` and `{b}` give no direction: put both on one part, more than 0.001 mm apart"
            ))),
            Err(Why::Beyond) => Err(NoLine::Wrong(format!(
                "`{a}` or `{b}` is more than 100 m from the origin, where nothing is measured: \
                 draw the machine nearer to it"
            ))),
            Err(why) => Err(NoLine::Open(self.why(why))),
        }
    }

    /// Why the first two places of a `backtrack` that is judged here give no direction.
    fn aimless(&self, spec: &PositionSpec) -> Option<String> {
        let on = |i: usize| self.place(i).ok();
        let (from, to) = (on(spec.places[0])?, on(spec.places[1])?);
        on(spec.point?)?;
        match self.line(spec, from, to) {
            Err(NoLine::Wrong(says)) => Some(says),
            _ => None,
        }
    }

    /// Why nothing is said past connector `c`, and what helps.
    fn unheld(&self, c: usize) -> String {
        let on = |i: usize| self.design.interfaces.get(i).map(|i| i.face.name.as_str());
        let Some(of) = self.design.connectors.get(c) else {
            return "a connector holds its two parts not in full".into();
        };
        let name = match (on(of.a), on(of.b)) {
            (Some(a), Some(b)) => format!("the {} `{a}` / `{b}`", of.kind.name()),
            _ => format!("a {}", of.kind.name()),
        };
        if of.kind.screw().is_some() {
            return format!(
                "how far {name} is turned in the end is not known, and that moves one place against \
                 the other: put the place on a part that the screw holds, or hold the screwed part \
                 against turning"
            );
        }
        if matches!(
            of.kind,
            ConnectorKind::Nested | ConnectorKind::Dovetail { .. }
        ) {
            return format!(
                "{name} does not hold its part by itself: what keeps it from coming out or turning \
                 is measured on the built parts, not here, and that moves one place against the \
                 other. Put the place on a part that is held, or hold this one with `glue` or bolts"
            );
        }
        let help = match of.kind {
            ConnectorKind::Bolted { .. } | ConnectorKind::BoltedWithWasher { .. } => {
                ": put in a second bolt"
            }
            _ => "",
        };
        format!(
            "{name} alone leaves its two parts free to move, and that moves one place against the \
             other{help}"
        )
    }

    fn why(&self, why: Why) -> String {
        let of = |j| self.sides(j);
        match why {
            Why::Open(_) => "a loop of the linkage does not close there".into(),
            Why::TurnsBack => {
                "the linkage is stretched out or folded up there, so the drive cannot \
                               go on"
                    .into()
            }
            Why::PastRange(j) => format!("{} is past its range there", of(j)),
            Why::TwoWays => "the linkage stands where it can go on two ways".into(),
            Why::Close => "two ways of the linkage come too close to be told apart there".into(),
            Why::Loose(j) => format!(
                "nothing decides where {} stands, and it moves one place against the other",
                of(j)
            ),
            Why::Unheld(c) => self.unheld(c),
            Why::Untreated(j) => {
                format!("what {} does between two positions is not bounded", of(j))
            }
            Why::Apart => "the two places are on parts that nothing connects".into(),
            Why::NoFrame => "a place has no proper frame".into(),
            Why::Beyond => "a length or a turn is above 100 m or 100 full turns".into(),
            Why::OutOfWork => format!("not decided within {WORK} solved positions"),
        }
    }

    fn judge(&self, spec: &PositionSpec, pred: &ObligationPredicate) -> Result<Told, String> {
        let mut on = Vec::new();
        let mut none = Vec::new();
        for (i, name) in spec.places.iter().chain(&spec.point).zip(&spec.names) {
            match self.place(*i) {
                Ok(p) => on.push(p),
                Err(why) => none.push((name, why)),
            }
        }
        match none.iter().min_by_key(|(_, why)| why.rank()) {
            Some((name, NoPlace::Missing)) => return Err(format!("`{name}` is not in it")),
            Some((name, NoPlace::Shared)) => {
                return Ok(Told::open(format!("`{name}` belongs to no single part")))
            }
            Some((name, NoPlace::Changed(why))) => return Err(no_frame(name, why)),
            None => {}
        }
        // (Two places on one part are where they are, wherever that stands.)
        let on_one = on.windows(2).all(|of| of[0].member == of[1].member);
        if !on_one && on.iter().any(|p| self.open.contains(&p.member)) {
            return Ok(Told::open(NO_PLACE));
        }
        let (a, b, line) = match on[..] {
            [a, b] => (a, b, None),
            [from, to, point] => match self.line(spec, from, to) {
                Ok(line) => (from, point, Some(line)),
                Err(NoLine::Wrong(says) | NoLine::Open(says)) => return Ok(Told::open(says)),
            },
            _ => return Ok(Told::open("it does not name its places")),
        };
        let held = match self.stated(spec) {
            Ok(Some(held)) => held,
            Ok(None) => {
                let says = "both places are in the assembly, but a joint of the drive position is \
                            not";
                return Ok(Told::open(says));
            }
            // (An error of the source: `wrong_drives`.)
            Err(((_, says), _)) => return Ok(Told::open(says)),
        };
        let forces = crate::spring_statics::requested(&self.design)
            && crate::spring_statics::has_forces(&self.design, &self.graph);
        if forces {
            let says = "springs, stops or loads decide where the parts stand, and this word follows \
                        the joints alone. In the settled pose `clearance(a, b)` measures between two \
                        parts";
            return Ok(Told::open(says));
        }
        let names = [0, 1].map(|i| spec.name(i));
        let ask = Ask {
            a,
            b,
            names,
            line,
            pred,
        };
        let machine = match Machine::new(&self.design, &self.graph, Vec::new()) {
            Ok(m) => m,
            Err(why) => return Ok(Told::open(self.why(why))),
        };
        let stated = held.clone();
        let mut told = self.decide(&ask, &machine, held);
        if told.at.is_empty() {
            told.at = stated;
        }
        if told.status == Status::Fail && ask.angle() && ask.at_most() {
            let drawn = measure::drawn(&machine, &a, &b);
            let off = |x: &f64| *x > pred.threshold.value + BAND.1;
            if let Some(x) = drawn.filter(off) {
                let says = "apart as drawn: check how the two markers are turned";
                told.detail += &format!(". They are {} {says}", ask.text(x));
            }
        }
        Ok(told)
    }

    fn decide(&self, ask: &Ask, machine: &Machine, mut held: Held) -> Told {
        let (a, b) = (ask.a, ask.b);
        if ![a, b].iter().all(|p| machine.stands(p.member)) {
            return Told::open("a place is on a part that nothing connects to the others");
        }
        let [on_the_way, reach] = match machine.reach(a.member, b.member) {
            Ok(r) => r,
            Err(why) => return Told::open(self.why(why)),
        };
        if on_the_way.is_empty() && ask.line.is_some() {
            return Told::open(ask.still());
        }
        // (Where a position is stated, the machine has to get there all the same.)
        if on_the_way.is_empty() && held.is_empty() {
            let fixed = |ask: &Ask| measure::fixed(machine, &ask.a, &ask.b, ask.angle());
            return match ask.either_way(fixed) {
                Ok((ask, (span, at))) => ask.rigid(span, at, RIGID),
                Err(why) => Told::open(self.why(why)),
            };
        }
        // A joint that is held for good.
        for &j in &reach {
            if self.design.mech_joints[j].kind.table().support {
                continue;
            }
            for s in self.design.motion_slots(j) {
                let of = self.design.motion_coordinate(s);
                if let (Some(v), None) = (of.at, of.range) {
                    held.push((s, v));
                }
            }
        }
        let is_held = |m: &Motion| held.iter().any(|(j, _)| m.joints.contains(j));
        let counts = |m: &&Motion| {
            m.joints
                .iter()
                .any(|j| reach.contains(&self.design.motion_ref(*j).joint))
                && !is_held(m)
        };
        let open: Vec<&Motion> = self.motions.iter().filter(counts).collect();
        let range = |j: usize| self.design.motion_coordinate(j).range.unwrap_or((0.0, 0.0));
        match (&open[..], held.split_first()) {
            ([], Some((&(j, v), rest))) => self.along(ask, (j, (v, v)), rest),
            ([], None) => {
                // (Decided all the same where what is free does not count.)
                let fixed = |ask: &Ask| measure::fixed(machine, &ask.a, &ask.b, ask.angle());
                if let (None, Ok((ask, (span, at)))) = (ask.line, ask.either_way(fixed)) {
                    return ask.rigid(
                        span,
                        at,
                        "the joints between the two places do not change it",
                    );
                }
                let j = on_the_way.first().copied().unwrap_or_default();
                Told::open(format!(
                    "{} between the two places has no range, so nothing says how far it moves",
                    self.sides(j)
                ))
            }
            ([one], _) if one.drives.len() == 1 => {
                self.along(ask, (one.drives[0], range(one.drives[0])), &held)
            }
            (several, _) => {
                // One after the other, the rest where it is built: what is broken there is broken.
                let mut names = Vec::new();
                let mut ends = String::new();
                for (i, m) in several.iter().enumerate() {
                    let others = several.iter().enumerate().filter(|(k, _)| *k != i);
                    let mut still = held.clone();
                    still.extend(others.filter_map(|(_, o)| {
                        let j = o.drives.first()?;
                        Some((*j, self.design.motion_coordinate(*j).at.unwrap_or(0.0)))
                    }));
                    // (Where a loop ties a drive to another open one, that one can make way for it.)
                    let ties = |j: usize| {
                        let tied = machine.tied(j).unwrap_or_else(|_| reach.clone());
                        let mut others = several.iter().enumerate().filter(|(k, _)| *k != i);
                        others.any(|(_, o)| {
                            o.joints
                                .iter()
                                .any(|k| tied.contains(&self.design.motion_ref(*k).joint))
                        })
                    };
                    for &j in &m.drives {
                        names.push(self.sides(j));
                        let told = self.along(ask, (j, range(j)), &still);
                        let stuck = told.value.is_none();
                        // (How far a place goes back belongs to the whole motion.)
                        let shown = match stuck {
                            true => m.drives.len() == 1 && !ties(j),
                            false => ask.line.is_none(),
                        };
                        if told.status == Status::Fail && shown {
                            return told;
                        }
                        if stuck && ends.is_empty() {
                            ends = format!(". With the others as built {}", told.detail);
                        }
                    }
                }
                let says = match several.len() {
                    1 => "it is not clear which joint drives the machine: put `at` on one of",
                    _ if ask.line.is_some() => {
                        "several joints move the point, and `backtrack` takes no drive position: ask it \
                          of a second `emit` that has a `glue` in place of all but one of"
                    }
                    _ => {
                        "several joints move the two places against each other, and only one can \
                          be left open: state the position of all but one of"
                    }
                };
                Told::open(format!("{says} {}{ends}", names.join(", ")))
            }
        }
    }

    /// Whether no loop ties one of these joints to another one of them. Then none can make way for
    /// another, and in which order they move makes no difference.
    fn untied(&self, joints: &[usize]) -> bool {
        let Ok(machine) = Machine::new(&self.design, &self.graph, Vec::new()) else {
            return false;
        };
        joints.iter().enumerate().all(|(i, &j)| {
            let tied = machine.tied(j);
            tied.is_ok_and(|t| !joints[i + 1..].iter().any(|k| t.contains(k)))
        })
    }

    /// Over the range of one drive, the others held.
    fn along(&self, ask: &Ask, drive: (usize, (f64, f64)), held: &[(usize, f64)]) -> Told {
        let (j, (lo, hi)) = drive;
        let over = (lo != hi).then_some(drive);
        let stop = |s: &Stop, end: f64| {
            let (status, gets) = match s.shown {
                true => (Status::Fail, "does not get to"),
                false => (Status::Indeterminate, "is not shown to get to"),
            };
            let to = Shown::of(&self.design, j);
            Told {
                status,
                over,
                ..Told::open(format!(
                    "{} {gets} {}, only to {}: {}",
                    self.sides(j),
                    to.text(end),
                    to.text(s.after),
                    self.why(s.why)
                ))
            }
        };
        let mut way = match Way::prove(&self.design, &self.graph, drive, held, WORK) {
            Ok(way) => way,
            Err(Stop {
                why: why @ Why::Unheld(_),
                ..
            }) => return Told::open(self.why(why)),
            Err(s) => {
                // (Several drives in one loop may get there one after the other.)
                let all: Vec<usize> = held.iter().map(|h| h.0).chain([j]).collect();
                let shown = s.shown && (held.is_empty() || self.untied(&all));
                let (status, gets) = match shown {
                    true => (Status::Fail, "does not get"),
                    false => (Status::Indeterminate, "is not shown to get"),
                };
                let mut stands: Vec<String> = held.iter().map(|&(k, v)| self.at(k, v)).collect();
                stands.push(self.at(j, 0.0_f64.clamp(lo, hi.max(lo))));
                let detail = format!(
                    "the machine {gets} from the drawing to where {}: {}",
                    stands.join(" and "),
                    self.why(s.why)
                );
                return Told {
                    status,
                    over,
                    ..Told::open(detail)
                };
            }
        };
        // Where it ends short: what is shown breaks the requirement wherever the places are.
        let ends = [(way.low, lo), (way.high, hi)];
        let short = |shown: bool| {
            let mut of = ends.iter().filter_map(|(s, end)| Some((s.as_ref()?, *end)));
            let one = of.find(|(s, _)| s.shown == shown);
            one.map(|(s, end)| stop(s, end))
        };
        let unknown = |why| {
            short(true).unwrap_or_else(|| Told {
                over,
                ..Told::open(self.why(why))
            })
        };
        let whole = way.low.is_none() && way.high.is_none();
        if let Some(line) = ask.line {
            let enough = |t: &Travel| ask.went(t).0 != Status::Indeterminate;
            let went = match way.travel(&ask.a, &ask.b, line, (lo, hi), enough) {
                Ok(t) => t,
                Err(why) => return unknown(why),
            };
            let (status, value, bound, says) = ask.went(&went);
            if status != Status::Fail {
                if let Some(told) = short(true).or_else(|| short(false)) {
                    return told;
                }
            }
            let shown = Shown::of(&self.design, j);
            let from_to = [lo, hi].map(|q| shown.text(q));
            return Told {
                status,
                value,
                bound: bound.filter(|_| whole),
                at: held.to_vec(),
                over,
                detail: format!(
                    "{says} as {} goes from {} to {}",
                    self.sides(j),
                    from_to[0],
                    from_to[1]
                ),
            };
        }
        let enough = |e: &Extent| ask.status(e) != Status::Indeterminate;
        let found = ask.either_way(|ask| match ask.angle() {
            true => way.angle(&ask.a, &ask.b, (lo, hi), enough),
            false => way.distance(&ask.a, &ask.b, (lo, hi), enough),
        });
        let (ask, found) = match found {
            Ok(found) => found,
            Err(why) => return unknown(why),
        };
        let status = ask.status(&found);
        if status != Status::Fail {
            if let Some(told) = short(true).or_else(|| short(false)) {
                return told;
            }
        }
        let told = ask.of(&found);
        let shown = Shown::of(&self.design, j);
        let where_ = match lo == hi {
            true => {
                let all: Vec<String> = std::iter::once(&(j, lo))
                    .chain(held)
                    .map(|&(k, v)| self.at(k, v))
                    .collect();
                all.join(" and ")
            }
            false if status == Status::Pass => {
                format!(
                    "{} from {} to {}",
                    self.sides(j),
                    shown.text(lo),
                    shown.text(hi)
                )
            }
            false => self.at(j, told.at),
        };
        let detail = match status {
            Status::Pass if lo == hi => format!("{} with {where_}", ask.text(told.value)),
            Status::Pass => format!(
                "{} {} (seen {}) with {where_}",
                ask.side(),
                ask.text(told.bound),
                ask.text(told.value)
            ),
            Status::Fail => format!("{} with {where_}", ask.stands(&told)),
            Status::Indeterminate => format!(
                "{} with {where_}, but {} {} is all that is shown",
                ask.stands(&told),
                ask.side(),
                ask.text(told.bound)
            ),
        };
        Told {
            status,
            value: Some(told.value),
            bound: whole.then_some(told.bound),
            at: std::iter::once((j, if lo == hi { lo } else { told.at }))
                .chain(held.iter().copied())
                .collect(),
            over,
            detail,
        }
    }
}

/// One comparison of two places in one assembly.
#[derive(Clone, Copy)]
struct Ask<'a> {
    a: Place,
    b: Place,
    names: [&'a str; 2],
    /// Of `backtrack`: the direction, in the frame of `a`, that `b` is to move in.
    line: Option<[f64; 3]>,
    pred: &'a ObligationPredicate,
}

impl Ask<'_> {
    /// What `measure` finds. A distance is the same from both places, but only from one of them it
    /// may be plain that a free turn does not change it: that of a part about an axis which the
    /// other one is on.
    fn either_way<T>(
        &self,
        mut measure: impl FnMut(&Self) -> Result<T, Why>,
    ) -> Result<(Self, T), Why> {
        let first = measure(self);
        if let (Err(Why::Loose(_) | Why::Unheld(_)), false, None) =
            (&first, self.angle(), self.line)
        {
            let ([a, b], [m, n]) = ([self.a, self.b], self.names);
            let turned = Ask {
                a: b,
                b: a,
                names: [n, m],
                ..*self
            };
            if let Ok(found) = measure(&turned) {
                return Ok((turned, found));
            }
        }
        first.map(|found| (*self, found))
    }

    fn angle(&self) -> bool {
        matches!(self.pred.metric, Metric::FrameAngle(_))
    }

    fn band(&self) -> f64 {
        if self.angle() {
            BAND.1
        } else {
            BAND.0
        }
    }

    fn at_most(&self) -> bool {
        matches!(self.pred.op, CompareOp::Le | CompareOp::Lt)
    }

    /// The end of the values that the limit binds.
    fn of(&self, e: &Extent) -> Bound {
        if self.at_most() {
            e.greatest
        } else {
            e.least
        }
    }

    fn status(&self, e: &Extent) -> Status {
        // The bounds are wider than what they hold by one band.
        let (b, limit, band) = (self.of(e), self.pred.threshold.value, 2.0 * self.band());
        let (kept, broken) = match self.pred.op {
            CompareOp::Le => (b.bound <= limit + band, b.seen > limit),
            CompareOp::Lt => (b.bound <= limit, b.seen > limit),
            CompareOp::Ge => (b.bound >= limit - band, b.seen < limit),
            // (A bound that is cut at 0 shows no more than that.)
            CompareOp::Gt => (b.bound > limit, b.seen < limit),
            CompareOp::Eq => (false, false),
        };
        match (kept, broken) {
            (_, true) => Status::Fail,
            (true, false) => Status::Pass,
            (false, false) => Status::Indeterminate,
        }
    }

    fn still(&self) -> &'static str {
        "the point is not shown to move along the line at all, so it cannot be said that it moves \
         one way: it is not connected to a drive, or the line is not the one it moves on"
    }

    /// How far it goes back, seen and at most: with the drive going up or going down, the smaller
    /// counts.
    fn went(&self, t: &Travel) -> (Status, Option<f64>, Option<f64>, String) {
        let (limit, band) = (self.pred.threshold.value, 2.0 * self.band());
        if t.back.0 <= 0.0 && t.on.0 <= 0.0 {
            return (Status::Indeterminate, None, None, self.still().into());
        }
        let up = t.back.1 <= t.on.1;
        let (least, most) = if up { t.back } else { t.on };
        let kept = match self.pred.op {
            CompareOp::Le => most <= limit + band,
            _ => most <= limit,
        };
        let sense = if up {
            ""
        } else {
            " (the point moves towards `to` as the drive goes down)"
        };
        let seen = |x: f64| if x > 0.0 { x + self.band() } else { 0.0 };
        if t.back.0.min(t.on.0) > limit {
            let says = format!(
                "goes {} back, and {} with the drive running the other way,",
                self.text(seen(t.back.0)),
                self.text(seen(t.on.0))
            );
            let least = seen(t.back.0.min(t.on.0));
            return (Status::Fail, Some(least), Some(most), says);
        }
        let on = self.text(seen(if up { t.on.0 } else { t.back.0 }));
        if kept {
            let back = match most <= band {
                true => "never goes back".to_string(),
                false => format!("goes at most {} back", self.text(most)),
            };
            return (
                Status::Pass,
                Some(seen(least)),
                Some(most),
                format!("{back} and {on} on{sense}"),
            );
        }
        let says = format!(
            "goes {} back{sense}, but at most {} is all that is shown",
            self.text(seen(least)),
            self.text(most)
        );
        (Status::Indeterminate, Some(seen(least)), Some(most), says)
    }

    fn side(&self) -> &'static str {
        if self.at_most() {
            "at most"
        } else {
            "at least"
        }
    }

    /// What was seen, of a distance also where to: +X, +Y, +Z of the first place's frame.
    fn stands(&self, b: &Bound) -> String {
        let seen = self.text(b.value);
        if self.angle() {
            return seen;
        }
        let [a, on] = self.names;
        // (No `-0.0000`.)
        let [x, y, z] = b.apart.map(|x| (x * 1e4).round() / 1e4 + 0.0);
        format!(
            "{seen}, `{on}` stands ({x:.4}, {y:.4}, {z:.4})mm from `{a}` in the frame of `{a}`,"
        )
    }

    fn text(&self, v: f64) -> String {
        if self.angle() {
            format!("{:.4}°", v.to_degrees())
        } else {
            format!("{v:.4}mm")
        }
    }

    /// Two places that nothing moves against each other.
    fn rigid(&self, (lo, hi): (f64, f64), at: Solved, why: &str) -> Told {
        let bound = |seen, bound| Bound {
            seen,
            value: at.value,
            at: 0.0,
            apart: at.apart,
            bound,
        };
        let e = Extent {
            least: bound(hi, lo.max(0.0)),
            greatest: bound(lo, hi),
        };
        let status = self.status(&e);
        let near = match status {
            Status::Indeterminate => ", which is too near the limit to tell",
            _ => "",
        };
        Told {
            status,
            value: Some(at.value),
            bound: Some(self.of(&e).bound),
            ..Told::open(format!("{}, always{near}: {why}", self.text(at.value)))
        }
    }
}

/// The requirements that name a place, each with its index in [`Design::obligations`], on the
/// assemblies with these root shapes (none: the design's own).
pub fn judge(design: &Design, roots: &[ShapeId]) -> BTreeMap<usize, ObligationResult> {
    let asked = |o: &crate::ir::Obligation| {
        let pred = o.predicate.clone()?;
        let spec = design.positions.get(pred.metric.position()?.0)?;
        Some((pred, spec))
    };
    let mut out = BTreeMap::new();
    if design.positions.is_empty() {
        return out;
    }
    let all = assemblies(design, roots);
    for (i, o) in design.obligations.iter().enumerate() {
        let Some((pred, spec)) = asked(o) else {
            continue;
        };
        let mut worst: Option<(usize, Told)> = None;
        let mut skipped = Vec::new();
        let rank = |t: &Told| match t.status {
            Status::Pass => 0,
            Status::Indeterminate => 1,
            Status::Fail => 2,
        };
        let up = matches!(pred.op, CompareOp::Le | CompareOp::Lt);
        let farther = |t: &Told, than: &Told| match (t.value, than.value) {
            (Some(x), Some(y)) if up => x > y,
            (Some(x), Some(y)) => x < y,
            _ => false,
        };
        let worse = |t: &Told, than: &Told| {
            rank(t) > rank(than) || (rank(t) == rank(than) && farther(t, than))
        };
        for asm in &all {
            let n = asm.emit;
            match asm.judge(spec, &pred) {
                Ok(told) => {
                    if worst.as_ref().is_none_or(|(_, w)| worse(&told, w)) {
                        worst = Some((n, told));
                    }
                }
                Err(why) => skipped.push(format!("emit #{n}: {why}")),
            }
        }
        let mut result = indeterminate_obligation(o, "");
        let mut found = Found {
            op: pred.op,
            emit: None,
            value: None,
            bound: None,
            at: Held::new(),
            over: None,
        };
        match worst {
            None => {
                result.detail = format!(
                    "no emitted assembly holds the places ({})",
                    skipped.join("; ")
                );
            }
            Some((n, told)) => {
                (result.status, result.measured) = (told.status, told.value);
                found = Found {
                    op: pred.op,
                    emit: Some(n),
                    value: told.value,
                    bound: told.bound,
                    at: told.at,
                    over: told.over,
                };
                result.detail = format!("{}. Without play in the joints", told.detail);
                if all.len() > 1 {
                    result.detail.push_str(&format!(" (emit #{n}"));
                    if !skipped.is_empty() {
                        result
                            .detail
                            .push_str(&format!("; not in {}", skipped.join("; ")));
                    }
                    result.detail.push(')');
                }
            }
        }
        result.placed = Some(found);
        out.insert(i, result);
    }
    out
}

/// The drive positions that no joint has, and lines that are none: errors of the source.
pub fn wrong_places(design: &Design, roots: &[ShapeId]) -> Vec<Diagnostic> {
    let mut out: Vec<Diagnostic> = Vec::new();
    if design.positions.is_empty() {
        return out;
    }
    let all = assemblies(design, roots);
    for spec in &design.positions {
        for (&i, name) in spec.places.iter().chain(&spec.point).zip(&spec.names) {
            let on: Vec<_> = all.iter().map(|asm| asm.place(i)).collect();
            let changed = on.iter().find_map(|p| match p {
                Err(NoPlace::Changed(why)) => Some(why),
                _ => None,
            });
            let Some(why) = changed.filter(|_| !on.iter().any(|p| p.is_ok())) else {
                continue;
            };
            let marker = design.interfaces.get(i).map_or(spec.span, |f| f.span);
            let d = Diagnostic::error(no_frame(name, why), marker).with_code("E0787");
            if !out.contains(&d) {
                out.push(d);
            }
        }
    }
    for asm in all {
        for spec in &design.positions {
            if let Some(says) = asm.aimless(spec) {
                let d = Diagnostic::error(says, spec.span).with_code("E0787");
                if !out.contains(&d) {
                    out.push(d);
                }
            }
            if let Err(((code, says), at)) = asm.stated(spec) {
                let d = Diagnostic::error(says, at.span).with_code(code);
                if !out.contains(&d) {
                    out.push(d);
                }
            }
        }
    }
    out
}
