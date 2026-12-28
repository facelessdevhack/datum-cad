//! The verdict on a limit of a drive force, a drive torque or a stop reaction, judged over the
//! travel of the machine: a pose that breaks the limit fails it, and it passes over a motion only
//! where the effort is bounded all the way. Where it is not, the line says that only the built
//! position was judged.

use super::{
    bounded_reaction, decided_obligation, evaluate_predicate, indeterminate_obligation,
    measured_obligation, ObligationResult, Status,
};
use crate::geom::GeometryBackend;
use crate::ir::{CompareOp, Metric, Obligation, ObligationPredicate};
use crate::motion_check::effort::{EffortSweep, Machine};
use crate::spring_statics::{Equilibrium, ReactionBounds};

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
                drive.effort.value().map(Effort::Value)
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

    /// The verdict over the travel. `more`: there are drives that `sweeps` has not.
    pub(super) fn over_travel(
        &self,
        built: &Equilibrium,
        machine: &Machine<'_>,
        (sweeps, more): (&[EffortSweep], bool),
        backend: &mut impl GeometryBackend,
    ) -> Option<ObligationResult> {
        let mut result = self.as_built(built)?;
        let design = machine.design;
        // The pose that breaks it by the most comes first.
        let mut broken: Vec<(f64, &EffortSweep, f64, &Equilibrium, ObligationResult)> = Vec::new();
        for sweep in sweeps {
            for (q, pose) in &sweep.samples {
                let Some(effort) = self.at(pose) else {
                    continue;
                };
                let there = self.judged(effort);
                if there.status == Status::Fail {
                    broken.push((self.excess(effort), sweep, *q, pose, there));
                }
            }
        }
        broken.sort_by(|a, b| b.0.total_cmp(&a.0));
        let worst = broken
            .first()
            .map(|(_, sweep, q, ..)| sweep.place(design, *q));
        for (_, sweep, q, pose, mut there) in broken {
            if machine.proven(pose, backend) {
                there.detail += &format!("; with {}", sweep.place(design, q));
                return Some(there);
            }
        }
        if result.status == Status::Fail {
            return Some(result);
        }
        if let Some(place) = worst {
            return Some(indeterminate_obligation(
                self.obligation,
                &format!(
                    "{}; the limit is broken with {place}, where the stops that carry are not \
                     proven to bear",
                    result.detail
                ),
            ));
        }
        if result.measured.is_none() && result.status == Status::Indeterminate {
            return Some(result);
        }
        // The motions over which the effort is bounded, and what it is there.
        let mut ends: Vec<Effort> = Vec::new();
        let (mut over, mut open): (Vec<&EffortSweep>, Vec<&EffortSweep>) = Default::default();
        for sweep in sweeps {
            let known = sweep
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
        if !over.is_empty() {
            ends.extend(self.at(built));
            result = self.within(&ends);
            let motions: Vec<String> = over.iter().map(|s| s.motion(design)).collect();
            result.detail += &format!("; over {}", motions.join(" and over "));
        }
        let moves = self.drive.is_some() || !sweeps.is_empty();
        if over.is_empty() && moves {
            result.detail += "; in the built position only";
        } else if !open.is_empty() || more {
            let mut named: Vec<String> = open.iter().map(|s| s.drive(design)).collect();
            named.extend(more.then(|| "the other drives".to_string()));
            result.detail += &format!("; for {} in the built position only", named.join(", "));
        }
        Some(result)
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
