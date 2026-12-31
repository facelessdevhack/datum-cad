//! A prescribed motion in the joint's own coordinates, in mm and radians.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use crate::diag::{Diagnostic, Label};
use crate::ir::{Design, MotionRef};
use crate::span::Span;

#[derive(Clone, Debug, PartialEq)]
pub struct Couple {
    pub leader: MotionRef,
    pub follower: MotionRef,
    pub law: Law,
    pub names: [String; 2],
    pub span: Span,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Law {
    Ratio(f64),
    Table(Vec<(f64, f64)>),
}

pub(crate) fn slope(w: &[(f64, f64)]) -> f64 {
    (w[1].1 - w[0].1) / (w[1].0 - w[0].0)
}

impl Law {
    pub fn value(&self, x: f64) -> Option<f64> {
        let y = match self {
            Self::Ratio(r) => x * r,
            Self::Table(points) => {
                let (lo, hi) = (points.first()?.0, points.last()?.0);
                if super::outside_range(x, (lo, hi)) {
                    return None;
                }
                let x = x.max(lo).min(hi);
                let i = points.partition_point(|p| p.0 < x);
                let &(b, v) = points.get(i)?;
                if b == x {
                    v
                } else {
                    let &(a, u) = points.get(i.checked_sub(1)?)?;
                    u + (v - u) * ((x - a) / (b - a))
                }
            }
        };
        y.is_finite().then_some(y)
    }

    /// Local follower units per leader unit. At the final point use the incoming segment.
    pub(crate) fn derivative(&self, x: f64) -> Option<f64> {
        match self {
            Self::Ratio(r) => Some(*r),
            Self::Table(points) => {
                let i = points
                    .partition_point(|p| p.0 <= x)
                    .max(1)
                    .min(points.len().checked_sub(1)?);
                let rate = slope(points.get(i.checked_sub(1)?..=i)?);
                rate.is_finite().then_some(rate)
            }
        }
    }

    /// Least and greatest output over a closed interval and a witnessing input for each.
    pub(crate) fn extrema(&self, a: f64, b: f64) -> Option<[(f64, f64); 2]> {
        let start = (a, self.value(a)?);
        let mut ends = [start; 2];
        let mut visit = |p: (f64, f64)| {
            if p.1 < ends[0].1 {
                ends[0] = p;
            }
            if p.1 > ends[1].1 {
                ends[1] = p;
            }
        };
        if let Self::Table(points) = self {
            for &(x, y) in points {
                if x > a.min(b) && x < a.max(b) {
                    visit((x, y));
                }
            }
        }
        visit((b, self.value(b)?));
        Some(ends)
    }

    pub(crate) fn validate(
        &self,
        range: Option<(f64, f64)>,
        angles: [bool; 2],
    ) -> Result<(), String> {
        let show = |x: f64, angle| {
            if angle {
                format!("{}deg", x.to_degrees())
            } else {
                format!("{x}mm")
            }
        };
        if let Self::Table(points) = self {
            if points.len() < 2 {
                return Err("give at least two points".into());
            }
            for w in points.windows(2) {
                let [(x, y), (a, b)] = [w[0], w[1]];
                if a <= x {
                    return Err(format!(
                        "leader positions must be strictly increasing, got {} then {}",
                        show(x, angles[0]),
                        show(a, angles[0])
                    ));
                }
                if !(a - x).is_finite() || !(b - y).is_finite() {
                    return Err("the change between two positions is too large".into());
                }
            }
            for x in [0.0]
                .into_iter()
                .chain(range.into_iter().flat_map(|(a, b)| [a, b]))
            {
                let (lo, hi) = (points[0].0, points[points.len() - 1].0);
                if super::outside_range(x, (lo, hi)) {
                    return Err(format!(
                        "leader at {} is outside the table from {} to {}",
                        show(x, angles[0]),
                        show(lo, angles[0]),
                        show(hi, angles[0])
                    ));
                }
            }
            if let Some(y) = self.value(0.0).filter(|v| v.abs() > 1e-6) {
                return Err(format!(
                    "at leader zero the follower differs from the drawn pose by {}",
                    show(y, angles[1])
                ));
            }
        }
        if range.is_some_and(|(a, b)| self.value(a).is_none() || self.value(b).is_none()) {
            return Err("the follower's travel is not finite".into());
        }
        Ok(())
    }
}

impl Couple {
    pub(crate) fn propagate(
        &self,
        design: &Design,
        ranges: &mut BTreeMap<MotionRef, (f64, f64)>,
    ) -> Result<(), Diagnostic> {
        let range = ranges
            .get(&self.leader)
            .copied()
            .or(design.motion_coordinate(self.leader.slot(design)).range);
        self.check_domain(design, range)?;
        if let Some([(_, lo), (_, hi)]) = range.and_then(|(a, b)| self.law.extrema(a, b)) {
            ranges.insert(self.follower, (lo, hi));
        }
        Ok(())
    }

    fn check_domain(&self, design: &Design, range: Option<(f64, f64)>) -> Result<(), Diagnostic> {
        let angles = [self.leader, self.follower]
            .map(|m| design.mech_joints[m.joint].kind.angular(m.component));
        self.law.validate(range, angles).map_err(|why| {
            Diagnostic::error(format!("`couple`: {why}"), self.span).with_code("E0646")
        })
    }

    pub(crate) fn conflict(&self, why: &str, at: Span) -> Diagnostic {
        Diagnostic::error(
            format!(
                "`couple`: {} cannot follow {} here, {why}",
                self.names[1], self.names[0]
            ),
            self.span,
        )
        .with_code("E0647")
        .with_label(Label::new(at, "the other declaration"))
    }
}

/// The same dependency order for source laws, gear terms and their combination.
/// On a cycle, return indices of the motions still waiting for an input.
pub(super) fn dependency_order(
    producers: &BTreeMap<MotionRef, usize>,
    inputs: impl IntoIterator<Item = impl IntoIterator<Item = MotionRef>>,
) -> Result<Vec<usize>, Vec<usize>> {
    let n = producers.len();
    let mut next = vec![Vec::new(); n];
    let mut waiting = vec![0usize; n];
    let mut ready = VecDeque::new();
    for (i, sources) in inputs.into_iter().enumerate() {
        for m in sources {
            if let Some(&j) = producers.get(&m) {
                next[j].push(i);
                waiting[i] += 1;
            }
        }
        if waiting[i] == 0 {
            ready.push_back(i);
        }
    }
    let mut order = Vec::with_capacity(n);
    for _ in 0..n {
        let Some(i) = ready.pop_front() else {
            return Err((0..n).filter(|&j| waiting[j] != 0).collect());
        };
        order.push(i);
        for &j in &next[i] {
            waiting[j] -= 1;
            if waiting[j] == 0 {
                ready.push_back(j);
            }
        }
    }
    Ok(order)
}

/// Order the laws before any pose is built, including poses inside a group.
pub(crate) fn order(design: &mut Design) -> Result<(), Diagnostic> {
    let calls = &design.couples;
    let mut of = BTreeMap::new();
    for (i, c) in calls.iter().enumerate() {
        let f = c.follower;
        let spec = &design.mech_joints[f.joint];
        if spec.coordinate(f.component).at.is_some() {
            return Err(c.conflict("the follower has an `at`", spec.span));
        }
        if let Some(first) = of.insert(f, i) {
            return Err(c.conflict("the follower already has a leader", calls[first].span));
        }
    }
    let order = dependency_order(&of, calls.iter().map(|c| [c.leader])).map_err(|pending| {
        let mut here = pending[0];
        for _ in 0..calls.len() {
            if let Some(&p) = of.get(&calls[here].leader) {
                here = p;
            }
        }
        let c = &calls[here];
        let at = of
            .get(&c.leader)
            .filter(|&&p| p != here)
            .map_or(design.mech_joints[c.leader.joint].span, |&p| calls[p].span);
        c.conflict("the motions form a cycle", at)
    })?;
    let mut rank = vec![0; calls.len()];
    let mut ranges = BTreeMap::new();
    for (n, i) in order.into_iter().enumerate() {
        if design.rack_drives.is_empty() {
            calls[i].propagate(design, &mut ranges)?;
        } else {
            // The travel of a rack follower is known only after seating the train.
            calls[i].check_domain(design, None)?;
        }
        rank[i] = n;
    }
    let mut calls: Vec<_> = rank
        .into_iter()
        .zip(std::mem::take(&mut design.couples))
        .collect();
    calls.sort_unstable_by_key(|c| c.0);
    design.couples = calls.into_iter().map(|(_, c)| c).collect();
    Ok(())
}

pub(crate) fn joints(design: &Design, graph: &crate::assembly::AssemblyGraph) -> BTreeSet<usize> {
    graph
        .edges
        .iter()
        .filter_map(|e| design.connectors.get(e.connector)?.kind.mech_joint())
        .collect()
}

impl Couple {
    pub(crate) fn in_graph(&self, joints: &BTreeSet<usize>) -> bool {
        joints.contains(&self.leader.joint) && joints.contains(&self.follower.joint)
    }
    pub fn assumption(&self) -> crate::basis::OpenPoint {
        crate::basis::OpenPoint {
            kind: crate::basis::OpenKind::Assumed,
            what: format!("motion of {} with {}", self.names[1], self.names[0]),
            why: Some("nothing in the design is seen to drive it".into()),
        }
    }
}

/// Prescribed motions of a deliverable in dependency order.
pub fn in_assembly<'a>(
    design: &'a Design,
    graph: &crate::assembly::AssemblyGraph,
) -> impl Iterator<Item = &'a Couple> {
    let here = if design.couples.is_empty() {
        BTreeSet::new()
    } else {
        joints(design, graph)
    };
    design.couples.iter().filter(move |c| c.in_graph(&here))
}

/// Open points of one assembly, in dependency order.
pub fn assumptions(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
) -> Vec<crate::basis::OpenPoint> {
    in_assembly(design, graph).map(Couple::assumption).collect()
}

#[test]
fn the_selected_coordinate_supplies_the_table_domain_and_the_stop() {
    use crate::ir::{Coordinate, MechJoint, MechKind};
    use crate::joint_table::{Motion::Along, Motions};

    let span = Span::new(0, 0);
    let mut design = Design::default();
    design.mech_joints.push(MechJoint {
        assumption: None,
        kind: MechKind::Motions(Motions::new(&[Along(0), Along(1)]).expect("two slides")),
        range: Some((0., 4.)),
        at: None,
        additional: vec![Coordinate {
            range: Some((0., 2.)),
            at: None,
        }],
        fit: None,
        span,
    });
    design.couples.push(Couple {
        leader: MotionRef {
            joint: 0,
            component: 1,
        },
        follower: MotionRef {
            joint: 0,
            component: 0,
        },
        law: Law::Table(vec![(0., 0.), (2., 4.)]),
        names: ["y".into(), "x".into()],
        span,
    });
    // 2 mm on y covers the whole 4 mm on x. Reversing the law drives y, so y cannot have an at.
    order(&mut design).expect("the table covers y");
    let c = &mut design.couples[0];
    std::mem::swap(&mut c.leader, &mut c.follower);
    c.law = Law::Ratio(0.5);
    design.mech_joints[0].additional[0].at = Some(1.);
    let error = order(&mut design).expect_err("two drivers for y");
    assert!(error.message.contains("at"), "{error:?}");
}
