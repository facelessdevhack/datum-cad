//! A prescribed motion in the joint's own coordinates, in mm and radians.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use crate::curve::{Bounds, Curve, Interval};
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
    Formula(std::sync::Arc<Curve>),
}

/// Halve towards a target in follower units. An input past the current
/// monotone branch returns None and shortens the search interval.
pub(crate) fn bisect(
    from: f64,
    end: f64,
    y: f64,
    target: f64,
    at: impl Fn(f64) -> Option<f64>,
) -> Option<f64> {
    let (mut a, mut b) = (from, end);
    let mut best = None;
    for _ in 0..64 {
        let x = a.midpoint(b);
        if x == a || x == b {
            break;
        }
        let Some(v) = at(x) else {
            b = x;
            continue;
        };
        if v == target {
            return Some(x);
        }
        if (v - target).abs() <= 1e-10 {
            best = Some(x);
        }
        if (target > y) == (v < target) {
            a = x;
        } else {
            b = x;
        }
    }
    best.or_else(|| (at(end) == Some(target)).then_some(end))
}

pub(crate) fn segment_rate(w: &[(f64, f64)]) -> f64 {
    (w[1].1 - w[0].1) / (w[1].0 - w[0].0)
}

impl Law {
    pub fn value(&self, x: f64) -> Option<f64> {
        let y = match self {
            Self::Ratio(r) => x * r,
            Self::Formula(c) => {
                let mut fuel = crate::eval::DEFAULT_FUEL;
                c.value(x, &mut fuel).ok()?
            }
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

    pub(crate) fn breakpoints(
        &self,
        lo: f64,
        hi: f64,
    ) -> impl DoubleEndedIterator<Item = f64> + '_ {
        let points = match self {
            Self::Table(points) if lo < hi => {
                let first = points.partition_point(|p| p.0 <= lo);
                let last = points.partition_point(|p| p.0 < hi);
                &points[first..last]
            }
            _ => &[][..],
        };
        let curve = match self {
            Self::Formula(c) => Some(c),
            _ => None,
        };
        points.iter().map(|p| p.0).chain(
            curve
                .into_iter()
                .flat_map(|c| c.breakpoints())
                .filter(move |&x| x > lo && x < hi),
        )
    }

    pub(crate) fn bounds(&self, lo: f64, hi: f64) -> Option<Bounds> {
        let endpoints =
            || Some(Interval::point(self.value(lo)?).hull(Interval::point(self.value(hi)?)));
        let (value, slope) = match self {
            Self::Formula(c) => {
                let mut fuel = crate::eval::DEFAULT_FUEL;
                let mut b = c.bounds(lo, hi, &mut fuel).ok()?;
                let x = lo.midpoint(hi);
                let error = Interval {
                    lo: -b.join_error,
                    hi: b.join_error,
                };
                let centered = Interval::point(c.value(x, &mut fuel).ok()?)
                    + (Interval { lo, hi } - Interval::point(x)) * b.slope
                    + error;
                b.value.lo = b.value.lo.max(centered.lo);
                b.value.hi = b.value.hi.min(centered.hi);
                return b.value.finite().then_some(b);
            }
            Self::Ratio(r) => (endpoints()?, Interval::point(*r)),
            Self::Table(points) => {
                let mut value = endpoints()?;
                let lo = lo.max(points.first()?.0).min(points.last()?.0);
                let hi = hi.max(points.first()?.0).min(points.last()?.0);
                // At a single pose include both one-sided slopes at a knot.
                let first = points
                    .partition_point(|p| p.0 < lo || (lo < hi && p.0 == lo))
                    .saturating_sub(1);
                let mut rates: Option<Interval> = None;
                for w in points[first..]
                    .windows(2)
                    .take_while(|w| w[0].0 < hi || (lo == hi && w[0].0 == hi))
                {
                    let rate = Interval::point(segment_rate(w));
                    if !rate.finite() {
                        return None;
                    }
                    rates = Some(rates.map_or(rate, |all| all.hull(rate)));
                    if w[1].0 < hi {
                        value = value.hull(Interval::point(w[1].1));
                    }
                }
                (value, rates?)
            }
        };
        Some(Bounds {
            value,
            slope,
            join_error: 0.,
        })
    }

    pub(crate) fn slope_at(&self, x: f64) -> Option<f64> {
        let s = self.bounds(x, x)?.slope;
        let scale = s.abs_max();
        if s.hi - s.lo > 1e-10 * scale.max(1.) {
            return None;
        }
        Some(s.lo.midpoint(s.hi))
    }

    /// Follow the branch containing `from`, in the given limits of the leader.
    pub(crate) fn inverse(&self, from: f64, target: f64, (lo, hi): (f64, f64)) -> Option<f64> {
        let y = self.value(from)?;
        if y == target {
            return Some(from);
        }
        if !target.is_finite() || !(lo..=hi).contains(&from) {
            return None;
        }
        let mut answer = None;
        for end in [lo, hi] {
            if from == end {
                continue;
            }
            let rising = (target > y) == (end > from);
            let found = bisect(from, end, y, target, |x| {
                let v = self.bounds(from.min(x), from.max(x))?;
                let sign = if rising {
                    v.slope.lo >= 0.
                } else {
                    v.slope.hi <= 0.
                };
                if !sign {
                    return None;
                }
                self.value(x)
            });
            if let Some(x) = found {
                if answer.is_some() {
                    return None;
                }
                answer = Some(x);
            }
        }
        answer
    }

    pub(crate) fn full_table(&self) -> Option<Bounds> {
        let Self::Table(p) = self else { return None };
        self.bounds(p.first()?.0, p.last()?.0)
    }

    /// Nearest change of slope within the joint range tolerance, before plain
    /// marks and endpoints. Only one-sided rates use the snapped position.
    pub(crate) fn at_knot(&self, x: f64) -> f64 {
        let Self::Table(points) = self else { return x };
        let close = |v| !super::outside_range(x, (v, v));
        let start = points.partition_point(|p| p.0 < x && !close(p.0));
        let corner = |i: usize| {
            i > 0
                && i + 1 < points.len()
                && segment_rate(&points[i - 1..=i]) != segment_rate(&points[i..=i + 1])
        };
        (start..points.len())
            .take_while(|&i| close(points[i].0))
            .min_by(|&a, &b| {
                corner(b)
                    .cmp(&corner(a))
                    .then_with(|| (points[a].0 - x).abs().total_cmp(&(points[b].0 - x).abs()))
            })
            .map_or(x, |i| points[i].0)
    }

    /// Follower units per leader unit at `x`, and whether a table has a corner there: then that of the segment which
    /// ends in it (`before`) or begins.
    pub(crate) fn derivative(&self, x: f64, before: bool) -> Option<(f64, bool)> {
        self.local_derivative(self.at_knot(x), before)
    }

    /// The actual segment under the pointer, even for moves shorter than the range tolerance.
    pub(crate) fn local_derivative(&self, x: f64, before: bool) -> Option<(f64, bool)> {
        match self {
            Self::Ratio(r) => Some((*r, false)),
            Self::Formula(_) => Some((self.slope_at(x)?, false)),
            Self::Table(points) => {
                let last = points.len().checked_sub(1)?;
                let rate = |end: usize| {
                    let end = end.clamp(1, last);
                    let rate = segment_rate(points.get(end - 1..=end)?);
                    rate.is_finite().then_some(rate)
                };
                let (to, on) = (
                    rate(points.partition_point(|p| p.0 < x))?,
                    rate(points.partition_point(|p| p.0 <= x))?,
                );
                Some((if before { to } else { on }, to != on))
            }
        }
    }

    /// Witnessed extremes at endpoints and explicit corners. A formula can also turn inside a piece.
    pub(crate) fn extrema(&self, a: f64, b: f64) -> Option<[(f64, f64); 2]> {
        if let Self::Formula(c) = self {
            let mut fuel = crate::eval::DEFAULT_FUEL;
            return c.travel_range(a.min(b), a.max(b), &mut fuel).ok();
        }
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
        for x in self.breakpoints(a.min(b), a.max(b)) {
            visit((x, self.value(x)?));
        }
        visit((b, self.value(b)?));
        Some(ends)
    }

    pub(crate) fn validate(
        &self,
        range: Option<(f64, f64)>,
        angles: [bool; 2],
        origin: Option<f64>,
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
        }
        if let Some(y) = origin.filter(|v| v.abs() > 1e-6) {
            return Err(format!(
                "at leader zero the follower differs from the drawn pose by {}",
                show(y, angles[1])
            ));
        }
        if !matches!(self, Self::Formula(_))
            && range.is_some_and(|(a, b)| self.value(a).is_none() || self.value(b).is_none())
        {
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
        fuel: &mut u64,
    ) -> Result<(), Diagnostic> {
        let range = ranges
            .get(&self.leader)
            .copied()
            .or(design.motion_coordinate(self.leader.slot(design)).range);
        self.check_domain(design, range, fuel)?;
        if let Some((lo, hi)) = range {
            let ends = match &self.law {
                Law::Formula(c) => Some(c.travel_range(lo, hi, fuel)?),
                law => law.extrema(lo, hi),
            };
            if let Some([(_, a), (_, b)]) = ends {
                ranges.insert(self.follower, (a, b));
            }
        }
        Ok(())
    }

    fn check_domain(
        &self,
        design: &Design,
        range: Option<(f64, f64)>,
        fuel: &mut u64,
    ) -> Result<(), Diagnostic> {
        let angles = [self.leader, self.follower]
            .map(|m| design.mech_joints[m.joint].kind.angular(m.component));
        let origin = match &self.law {
            Law::Formula(c) => Some(c.value(0., fuel)?),
            law => law.value(0.),
        };
        self.law.validate(range, angles, origin).map_err(|why| {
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
pub(crate) fn order(design: &mut Design, fuel: &mut u64) -> Result<(), Diagnostic> {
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
            calls[i].propagate(design, &mut ranges, fuel)?;
        } else {
            // The travel of a rack follower is known only after seating the train.
            calls[i].check_domain(design, None, fuel)?;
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
    order(&mut design, &mut 100_000).expect("the table covers y");
    let c = &mut design.couples[0];
    std::mem::swap(&mut c.leader, &mut c.follower);
    c.law = Law::Ratio(0.5);
    design.mech_joints[0].additional[0].at = Some(1.);
    let error = order(&mut design, &mut 100_000).expect_err("two drivers for y");
    assert!(error.message.contains("at"), "{error:?}");
}
