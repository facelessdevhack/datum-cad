//! The requirements about the place of a part, judged: in each emitted assembly that holds the
//! places, at the drive positions that are stated or over the whole motion.
//!
//! A limit counts as kept up to [`BAND`] beyond it, and as broken only where a solved position is
//! farther out.

use super::chain::Machine;
use super::{measure, Bound, Extent, Place, Stop, Travel, Way, Why, BAND};
use crate::assembly::{build_graph, AssemblyGraph};
use crate::diag::Diagnostic;
use crate::discharge::{indeterminate_obligation, ObligationResult, Status};
use crate::ir::{
    CompareOp, ConnectorKind, Design, DriveAt, MechKind, Metric, ObligationPredicate, PositionSpec,
    ShapeId,
};
use crate::motion_check::drives::{motions, Motion};
use crate::motion_check::Shown;
use crate::seating::Owner;
use std::collections::BTreeMap;

/// The most positions solved for one requirement in one assembly over one drive.
const WORK: usize = 4000;

/// What a requirement comes to in one assembly.
struct Told {
    status: Status,
    value: Option<f64>,
    detail: String,
}

impl Told {
    fn open(detail: impl Into<String>) -> Told {
        Told {
            status: Status::Indeterminate,
            value: None,
            detail: detail.into(),
        }
    }
}

/// An emitted assembly, and what moves in it.
struct Assembly<'d> {
    design: std::borrow::Cow<'d, Design>,
    graph: AssemblyGraph,
    motions: Vec<Motion>,
}

fn assemblies<'d>(design: &'d Design, roots: &[ShapeId]) -> Vec<Assembly<'d>> {
    let mut all: Vec<Option<ShapeId>> = Vec::new();
    for r in roots.iter().copied().map(Some) {
        if !all.contains(&r) {
            all.push(r);
        }
    }
    if all.is_empty() {
        all.push(None);
    }
    let of = |root| {
        let design = crate::joint::scoped_design(design, root);
        let graph = build_graph(&design);
        let motions = motions(&design, &graph);
        Assembly {
            design,
            graph,
            motions,
        }
    };
    all.into_iter().map(of).collect()
}

/// Why a drive position does not fit the joints: a code and what to say.
type Wrong = (&'static str, String);

/// The joints that stand still, and where.
type Held = Vec<(usize, f64)>;

impl Assembly<'_> {
    fn owner(&self, interface: usize) -> Owner {
        let shape = self.design.interfaces.get(interface).map(|i| i.face.shape);
        let of = shape.map(|s| crate::seating::owners(&self.design, &self.graph, &[s]));
        of.and_then(|o| o.first().copied())
            .unwrap_or(Owner::Missing)
    }

    /// `None`: it is not in this assembly.
    fn place(&self, interface: usize, name: &str) -> Result<Option<Place>, String> {
        let member = match self.owner(interface) {
            Owner::Missing => return Ok(None),
            Owner::Member(m) => m,
            _ => return Err(format!("`{name}` belongs to no single part")),
        };
        let shape = self.graph.parts.get(member).map(|p| p.shape);
        let frame = shape.and_then(|s| {
            crate::assembly::interface_member_frame(&self.design, interface, s).ok()?
        });
        match frame {
            Some(frame) => Ok(Some(Place { member, frame })),
            None => Err(format!("`{name}` has no frame on its finished part")),
        }
    }

    /// The faces of a joint as the reports name them.
    fn sides(&self, j: usize) -> String {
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
        match of {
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
        let Some((lo, hi)) = joint.range.filter(|_| joint.kind != MechKind::Rest) else {
            let says = match joint.kind {
                MechKind::Pivot => "give it a range (a full turn: `0deg, 360deg`)",
                MechKind::Rest => "a part that rests is not driven",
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
        let (v, shown) = (at.value.value, Shown::of(&self.design, j));
        // (Along a path the value is the arc length, as its range is.)
        if !(v >= lo - 1e-9 && v <= hi + 1e-9) {
            let zero = Shown::default();
            let text = |q: f64| match turns {
                true => shown.text(q),
                false => zero.text(q),
            };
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

    /// The joint whose drive takes `j` along: its position is the one to state.
    fn follows(&self, j: usize) -> Option<usize> {
        let stated = |&k: &usize| self.design.mech_joints[k].at.is_some();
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
            held.push((j, at.value.value));
        }
        Ok(Some(held))
    }

    /// The direction from one place to another that is fixed to it, in the frame of the first.
    fn line(&self, from: Place, to: Place) -> Option<[f64; 3]> {
        let machine = Machine::new(&self.design, &self.graph, Vec::new()).ok()?;
        machine.line(&from, &to)
    }

    fn no_line(&self, spec: &PositionSpec) -> String {
        let name = |i: usize| spec.names.get(i).map_or("it", String::as_str);
        format!(
            "`{}` and `{}` give no direction: put both on one part, apart from each other",
            name(0),
            name(1)
        )
    }

    /// Whether the first two places of a `backtrack` that are here give no direction.
    fn aimless(&self, spec: &PositionSpec) -> bool {
        let on = |k: usize| self.place(spec.places[k], "").ok().flatten();
        match (spec.point, on(0), on(1)) {
            (Some(_), Some(from), Some(to)) => self.line(from, to).is_none(),
            _ => false,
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
        for (i, name) in spec.places.iter().chain(&spec.point).zip(&spec.names) {
            match self.place(*i, name) {
                Ok(Some(p)) => on.push(p),
                Ok(None) => return Err(format!("`{name}` is not in it")),
                Err(why) => return Ok(Told::open(why)),
            }
        }
        let (a, b, line) = match on[..] {
            [a, b] => (a, b, None),
            [from, to, point] => match self.line(from, to) {
                Some(line) => (from, point, Some(line)),
                None => return Ok(Told::open(self.no_line(spec))),
            },
            _ => return Ok(Told::open("it does not name its places")),
        };
        let mut held = match self.stated(spec) {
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
        let ask = Ask { a, b, line, pred };
        let machine = match Machine::new(&self.design, &self.graph, Vec::new()) {
            Ok(m) => m,
            Err(why) => return Ok(Told::open(self.why(why))),
        };
        let [on_the_way, reach] = match machine.reach(a.member, b.member) {
            Ok(r) => r,
            Err(why) => return Ok(Told::open(self.why(why))),
        };
        if on_the_way.is_empty() && ask.line.is_some() {
            return Ok(Told::open(ask.still()));
        }
        if on_the_way.is_empty() {
            return Ok(match measure::fixed(&machine, &a, &b, ask.angle()) {
                Ok(span) => ask.rigid(span),
                Err(why) => Told::open(self.why(why)),
            });
        }
        // A joint that is held for good.
        for &j in &reach {
            let of = &self.design.mech_joints[j];
            if let (Some(v), None) = (of.at, of.range) {
                if of.kind != MechKind::Rest {
                    held.push((j, v));
                }
            }
        }
        let is_held = |m: &Motion| held.iter().any(|(j, _)| m.joints.contains(j));
        let counts = |m: &&Motion| m.joints.iter().any(|j| reach.contains(j)) && !is_held(m);
        let open: Vec<&Motion> = self.motions.iter().filter(counts).collect();
        let range = |j: usize| self.design.mech_joints[j].range.unwrap_or((0.0, 0.0));
        Ok(match (&open[..], held.split_first()) {
            ([], Some((&(j, v), rest))) => self.along(&ask, (j, (v, v)), rest),
            ([], None) => {
                let j = on_the_way.first().copied().unwrap_or_default();
                Told::open(format!(
                    "{} between the two places has no range, so nothing says how far it moves",
                    self.sides(j)
                ))
            }
            ([one], _) if one.drives.len() == 1 => {
                self.along(&ask, (one.drives[0], range(one.drives[0])), &held)
            }
            (several, _) => {
                // One after the other, the rest where it is built: what is broken there is broken.
                let mut names = Vec::new();
                for (i, m) in several.iter().enumerate() {
                    let others = several.iter().enumerate().filter(|(k, _)| *k != i);
                    let mut still = held.clone();
                    still.extend(others.filter_map(|(_, o)| {
                        let j = o.drives.first()?;
                        Some((*j, self.design.mech_joints[*j].at.unwrap_or(0.0)))
                    }));
                    for &j in &m.drives {
                        // (How far a place goes back belongs to the whole motion.)
                        if ask.line.is_some() {
                            names.push(self.sides(j));
                            continue;
                        }
                        let told = self.along(&ask, (j, range(j)), &still);
                        if told.status == Status::Fail && told.value.is_some() {
                            return Ok(told);
                        }
                        names.push(self.sides(j));
                    }
                }
                let says = match several.len() {
                    1 => "it is not clear which joint drives the machine: put `at` on one of",
                    _ => {
                        "several joints move the two places against each other, and only one can \
                          be left open: state the position of all but one of"
                    }
                };
                Told::open(format!("{says} {}", names.join(", ")))
            }
        })
    }

    /// Over the range of one drive, the others held.
    fn along(&self, ask: &Ask, drive: (usize, (f64, f64)), held: &[(usize, f64)]) -> Told {
        let (j, (lo, hi)) = drive;
        let stop = |s: &Stop, end: f64| {
            let status = match s.shown {
                true => Status::Fail,
                false => Status::Indeterminate,
            };
            let to = Shown::of(&self.design, j);
            Told {
                status,
                value: None,
                detail: format!(
                    "{} is not shown to get to {}, only to {}: {}",
                    self.sides(j),
                    to.text(end),
                    to.text(s.after),
                    self.why(s.why)
                ),
            }
        };
        let mut way = match Way::prove(&self.design, &self.graph, drive, held, WORK) {
            Ok(way) => way,
            Err(Stop {
                why: why @ Why::Unheld(_),
                ..
            }) => return Told::open(self.why(why)),
            Err(s) => {
                let status = match s.shown {
                    true => Status::Fail,
                    false => Status::Indeterminate,
                };
                let mut stands: Vec<String> = held.iter().map(|&(k, v)| self.at(k, v)).collect();
                stands.push(self.at(j, 0.0_f64.clamp(lo, hi.max(lo))));
                let detail = format!(
                    "the machine is not shown to get from the drawing to where {}: {}",
                    stands.join(" and "),
                    self.why(s.why)
                );
                return Told {
                    status,
                    value: None,
                    detail,
                };
            }
        };
        if let Some(line) = ask.line {
            let enough = |t: &Travel| ask.went(t).0 != Status::Indeterminate;
            let went = match way.travel(&ask.a, &ask.b, line, (lo, hi), enough) {
                Ok(t) => t,
                Err(why) => return Told::open(self.why(why)),
            };
            let (status, value, says) = ask.went(&went);
            let short = [(&way.low, lo), (&way.high, hi)];
            let short = short
                .iter()
                .find_map(|(s, end)| s.as_ref().map(|s| stop(s, *end)));
            if let Some(told) = short.filter(|_| status != Status::Fail) {
                return told;
            }
            let shown = Shown::of(&self.design, j);
            let from_to = [lo, hi].map(|q| shown.text(q));
            return Told {
                status,
                value,
                detail: format!(
                    "{says} as {} goes from {} to {}",
                    self.sides(j),
                    from_to[0],
                    from_to[1]
                ),
            };
        }
        let enough = |e: &Extent| ask.status(e) != Status::Indeterminate;
        let found = match ask.pred.metric {
            Metric::FrameAngle(_) => way.angle(&ask.a, &ask.b, (lo, hi), enough),
            _ => way.distance(&ask.a, &ask.b, (lo, hi), enough),
        };
        let found = match found {
            Ok(e) => e,
            Err(why) => return Told::open(self.why(why)),
        };
        let status = ask.status(&found);
        if status != Status::Fail {
            for (s, end) in [(&way.low, lo), (&way.high, hi)] {
                if let Some(s) = s {
                    return stop(s, end);
                }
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
            Status::Pass if lo == hi => format!("{} with {where_}", ask.text(ask.value(&told))),
            Status::Pass => format!("{} {} with {where_}", ask.side(), ask.text(told.bound)),
            Status::Fail => format!("{} with {where_}", ask.text(ask.value(&told))),
            Status::Indeterminate => format!(
                "{} with {where_}, but {} {} is all that is shown",
                ask.text(ask.value(&told)),
                ask.side(),
                ask.text(told.bound)
            ),
        };
        Told {
            status,
            value: Some(ask.value(&told)),
            detail,
        }
    }
}

/// One comparison of two places in one assembly.
struct Ask<'a> {
    a: Place,
    b: Place,
    /// Of `backtrack`: the direction, in the frame of `a`, that `b` is to move in.
    line: Option<[f64; 3]>,
    pred: &'a ObligationPredicate,
}

impl Ask<'_> {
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

    /// What was measured where the bound was seen, which is given out narrower by the band.
    fn value(&self, b: &Bound) -> f64 {
        let off = if self.at_most() {
            self.band()
        } else {
            -self.band()
        };
        if b.seen == 0.0 {
            0.0
        } else {
            (b.seen + off).max(0.0)
        }
    }

    fn status(&self, e: &Extent) -> Status {
        // The bounds are wider than what they hold by one band.
        let (b, limit, band) = (self.of(e), self.pred.threshold.value, 2.0 * self.band());
        let (kept, broken) = match self.pred.op {
            CompareOp::Le => (b.bound <= limit + band, b.seen > limit),
            CompareOp::Lt => (b.bound <= limit, b.seen > limit),
            CompareOp::Ge => (b.bound >= limit - band, b.seen < limit),
            CompareOp::Gt => (b.bound >= limit, b.seen < limit),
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

    /// How far it goes back: with the drive going up or going down, the smaller counts.
    fn went(&self, t: &Travel) -> (Status, Option<f64>, String) {
        let (limit, band) = (self.pred.threshold.value, 2.0 * self.band());
        if t.back.0 <= 0.0 && t.on.0 <= 0.0 {
            return (Status::Indeterminate, None, self.still().into());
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
            return (Status::Fail, Some(seen(t.back.0.min(t.on.0))), says);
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
                format!("{back} and {on} on{sense}"),
            );
        }
        let says = format!(
            "goes {} back{sense}, but at most {} is all that is shown",
            self.text(seen(least)),
            self.text(most)
        );
        (Status::Indeterminate, Some(seen(least)), says)
    }

    fn side(&self) -> &'static str {
        if self.at_most() {
            "at most"
        } else {
            "at least"
        }
    }

    fn text(&self, v: f64) -> String {
        if self.angle() {
            format!("{:.4}°", v.to_degrees())
        } else {
            format!("{v:.4}mm")
        }
    }

    /// Two places that no joint is between.
    fn rigid(&self, (lo, hi): (f64, f64)) -> Told {
        let mid = 0.5 * (lo + hi);
        let bound = |seen, bound| Bound {
            seen,
            at: 0.0,
            bound,
        };
        let e = Extent {
            least: bound(hi, lo.max(0.0)),
            greatest: bound(lo, hi),
        };
        Told {
            status: self.status(&e),
            value: Some(mid),
            detail: format!(
                "{}, always: no joint is between the two places, so this says nothing about the \
                 motion",
                self.text(mid)
            ),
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
        for (n, asm) in all.iter().enumerate() {
            match asm.judge(spec, &pred) {
                Ok(told) => {
                    if worst.as_ref().is_none_or(|(_, w)| rank(&told) > rank(w)) {
                        worst = Some((n, told));
                    }
                }
                Err(why) => skipped.push(format!("emit #{}: {why}", n + 1)),
            }
        }
        let mut result = indeterminate_obligation(o, "");
        match worst {
            None => {
                result.detail = format!(
                    "no emitted assembly holds the places ({})",
                    skipped.join("; ")
                );
            }
            Some((n, told)) => {
                (result.status, result.measured) = (told.status, told.value);
                result.detail = format!("{}. Without play in the joints", told.detail);
                if all.len() > 1 {
                    result.detail.push_str(&format!(" (emit #{}", n + 1));
                    if !skipped.is_empty() {
                        result
                            .detail
                            .push_str(&format!("; not in {}", skipped.join("; ")));
                    }
                    result.detail.push(')');
                }
            }
        }
        out.insert(i, result);
    }
    out
}

/// The drive positions that no joint has, and lines that are none: errors of the source.
pub fn wrong_places(design: &Design, roots: &[ShapeId]) -> Vec<Diagnostic> {
    let mut out: Vec<Diagnostic> = Vec::new();
    let asks = |p: &PositionSpec| p.point.is_some() || !p.at.is_empty();
    if !design.positions.iter().any(asks) {
        return out;
    }
    for asm in assemblies(design, roots) {
        for spec in &design.positions {
            if asm.aimless(spec) {
                let d = Diagnostic::error(asm.no_line(spec), spec.span).with_code("E0787");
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
