//! The verdict on a limit of a drive force, a drive torque or a stop reaction, judged over the
//! travel of the machine: a pose that breaks the limit fails it. Where the effort is bounded all the
//! way the line names the motion; where it is not, it says at how many poses the limit was looked
//! at. How hard a stop pushes AT LEAST is asked of the built position alone: a stop
//! that the drive leaves on the way pushes with nothing there, and that is no fault.

use super::{
    bounded_reaction, decided_obligation, evaluate_predicate, indeterminate_obligation,
    measured_obligation, ObligationResult, Status, BUILT_ONLY,
};
use crate::geom::GeometryBackend;
use crate::ir::{CompareOp, Metric, Obligation, ObligationPredicate};
use crate::motion_check::effort::{EffortSweep, Machine};
use crate::spring_statics::{Equilibrium, ReactionBounds};

/// At how many poses that break a limit the stops are asked for their proof.
const PROOFS: usize = 24;

/// One limit on an effort.
#[derive(Clone, Copy)]
pub(super) struct Limit<'a> {
    pub obligation: &'a Obligation,
    pub pred: &'a ObligationPredicate,
    /// The drive the effort is of; `None` for a stop's reaction.
    pub drive: Option<usize>,
}

/// What the balance tells of the effort at one pose.
#[derive(Clone, Copy)]
enum Effort {
    Value(f64),
    /// A stop's reaction, with the estimate where there is one.
    Within(ReactionBounds, Option<f64>),
}

impl Effort {
    /// The least and the most it can be.
    fn ends(self) -> [f64; 2] {
        match self {
            Effort::Value(v) => [v; 2],
            Effort::Within(b, _) => [b.lower, b.upper.unwrap_or(f64::INFINITY)],
        }
    }
}

impl Limit<'_> {
    fn at(&self, pose: &Equilibrium) -> Option<Effort> {
        match self.pred.metric {
            Metric::StopReaction(id) => {
                let stop = pose.stops.iter().find(|s| s.site == id)?;
                Some(Effort::Within(stop.bounds, stop.reaction.value()))
            }
            _ => {
                let mine = |d: &&crate::spring_statics::DriverEffort| {
                    Some(d.joint) == self.drive && d.component == 0
                };
                let drive = pose.drivers.iter().find(mine)?;
                match drive.effort {
                    crate::spring_statics::Effort::Sides(sides) => sides
                        .into_iter()
                        .map(Effort::Value)
                        .max_by(|a, b| self.excess(*a).total_cmp(&self.excess(*b))),
                    effort => effort.value().map(Effort::Value),
                }
            }
        }
    }

    fn judged(&self, effort: Effort) -> ObligationResult {
        match effort {
            Effort::Value(v) => measured_obligation(self.obligation, self.pred, v),
            Effort::Within(b, estimate) => {
                bounded_reaction(self.obligation, self.pred, b, estimate)
            }
        }
    }

    /// The verdict on the pose the machine is built in.
    pub(super) fn as_built(&self, pose: &Equilibrium) -> Option<ObligationResult> {
        self.at(pose).map(|e| self.judged(e))
    }

    /// Whether the limit holds wherever the machine goes: all but one that a stop pushes hard
    /// enough.
    fn everywhere(&self) -> bool {
        self.drive.is_some() || matches!(self.pred.op, CompareOp::Le | CompareOp::Lt)
    }

    /// How far the effort is certain to be beyond the limit.
    fn excess(&self, effort: Effort) -> f64 {
        let limit = self.pred.threshold.value;
        let [least, most] = effort.ends();
        match self.pred.op {
            CompareOp::Le | CompareOp::Lt => least - limit,
            CompareOp::Ge | CompareOp::Gt => limit - most,
            CompareOp::Eq => (least - limit).max(limit - most),
        }
    }

    /// The verdict over the travel. `built`: the balance where the machine is built, `None` where it
    /// has none.
    pub(super) fn over_travel(
        &self,
        built: Option<&Equilibrium>,
        machine: &Machine<'_>,
        sweeps: &[EffortSweep],
        backend: &mut impl GeometryBackend,
    ) -> ObligationResult {
        let as_built = built.and_then(|b| self.as_built(b));
        let unknown = as_built
            .as_ref()
            .is_none_or(|r| r.measured.is_none() && r.status == Status::Indeterminate);
        let mut result = as_built.unwrap_or_else(|| {
            indeterminate_obligation(
                self.obligation,
                "could not measure the effort at the verified settled pose",
            )
        });
        let design = machine.design;
        let moves = self.drive.is_some() || !sweeps.is_empty();
        // Every sweep with the poses looked at for its worst.
        type Looked<'s> = (&'s EffortSweep, Vec<(f64, Equilibrium)>);
        let worst = |pose: &Equilibrium| Some(self.excess(self.at(pose)?));
        let sweeps: Vec<Looked<'_>> = sweeps
            .iter()
            .filter(|_| self.everywhere())
            .map(|sweep| (sweep, machine.look_closer(sweep, &worst)))
            .collect();
        // The pose that breaks it by the most comes first.
        let mut broken: Vec<(f64, &EffortSweep, f64, &Equilibrium, ObligationResult)> = Vec::new();
        let mut undecided: Option<(f64, String, ObligationResult)> = None;
        for (sweep, closer) in &sweeps {
            for (q, pose) in sweep.samples.iter().chain(closer) {
                let Some(effort) = self.at(pose) else {
                    continue;
                };
                let there = self.judged(effort);
                let excess = self.excess(effort);
                if there.status == Status::Fail {
                    broken.push((excess, sweep, *q, pose, there));
                } else if there.status == Status::Indeterminate
                    && undecided.as_ref().is_none_or(|u| excess > u.0)
                {
                    undecided = Some((excess, sweep.place(design, *q), there));
                }
            }
        }
        broken.sort_by(|a, b| b.0.total_cmp(&a.0));
        let worst = broken
            .first()
            .map(|(_, sweep, q, ..)| sweep.place(design, *q));
        // (A proof builds the machine: of many poses it is tried at some, the worst one first.)
        let step = broken.len().div_ceil(PROOFS).max(1);
        for (_, sweep, q, pose, mut there) in broken.into_iter().step_by(step) {
            if machine.proven(pose, backend) {
                there.detail += &format!("; with {}", sweep.place(design, q));
                return there;
            }
        }
        if result.status == Status::Fail {
            return result;
        }
        if let Some(place) = worst {
            return indeterminate_obligation(
                self.obligation,
                &format!(
                    "{}; the limit is broken with {place}, where the stops that carry are not \
                     proven to bear",
                    result.detail
                ),
            );
        }
        if unknown {
            return result;
        }
        if let Some((_, place, mut there)) = undecided {
            there.detail += &format!("; with {place}");
            return there;
        }
        // The motions over which the effort is bounded, and what it is there.
        let mut ends: Vec<Effort> = Vec::new();
        let (mut over, mut open): (Vec<&Looked<'_>>, Vec<&Looked<'_>>) = Default::default();
        for sweep in &sweeps {
            let known = sweep
                .0
                .ends(self.drive)
                .and_then(|[a, b]| Some([self.at(a)?, self.at(b)?]))
                .filter(|ends| ends.iter().all(|e| e.ends()[1].is_finite()));
            match known {
                Some(known) => {
                    ends.extend(known);
                    over.push(sweep);
                }
                None => open.push(sweep),
            }
        }
        let named = |sweeps: &[&Looked<'_>]| {
            let motions: Vec<String> = sweeps.iter().map(|s| s.0.motion(design)).collect();
            motions.join(" and over ")
        };
        if !over.is_empty() {
            ends.extend(built.and_then(|b| self.at(b)));
            result = self.within(&ends);
            result.detail += &format!("; over {}", named(&over));
        }
        if !open.is_empty() {
            let poses = || open.iter().flat_map(|s| s.0.samples.iter().chain(&s.1));
            let (all, told) = (
                poses().count(),
                poses().filter(|(_, p)| self.at(p).is_some()).count(),
            );
            let poses = if told == all {
                format!("{all}")
            } else {
                format!("{told} of {all}")
            };
            let and = if over.is_empty() { "" } else { "and " };
            result.detail += &format!(
                "; {and}at {poses} poses over {}, not proven between them",
                named(&open)
            );
        } else if over.is_empty() && moves {
            result.detail += BUILT_ONLY;
        }
        result
    }

    /// The verdict on an effort that lies between those of `poses`, none of which breaks the limit.
    fn within(&self, poses: &[Effort]) -> ObligationResult {
        let least = poses
            .iter()
            .map(|e| e.ends()[0])
            .fold(f64::INFINITY, f64::min);
        let most = poses
            .iter()
            .map(|e| e.ends()[1])
            .fold(f64::NEG_INFINITY, f64::max);
        if poses.iter().all(|e| matches!(e, Effort::Value(_))) {
            let status = crate::joint::worst(
                evaluate_predicate(least, self.pred),
                evaluate_predicate(most, self.pred),
            );
            return decided_obligation(self.obligation, self.pred, [least, most], status);
        }
        let bounds = ReactionBounds {
            lower: least,
            upper: Some(most),
        };
        // The number told is the estimate nearest the limit.
        let limit = self.pred.threshold.value;
        let estimate = poses
            .iter()
            .filter_map(|e| match e {
                Effort::Value(v) => Some(*v),
                Effort::Within(_, estimate) => *estimate,
            })
            .min_by(|a, b| (a - limit).abs().total_cmp(&(b - limit).abs()));
        bounded_reaction(self.obligation, self.pred, bounds, estimate)
    }
}
