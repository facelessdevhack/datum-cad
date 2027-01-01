//! Monotone stretches of follower motion in the swept driver's coordinates (mm or radians).

use super::along::Turned;
use super::{MAX_SAMPLES, SUBDIVISION_DEPTH};
use crate::curve::{Bounds, Interval};
use crate::ir::{Design, MotionRef};
use crate::mechanism::couple::{segment_rate, Law};
use crate::mechanism::gears::Coupling;
use std::collections::{BTreeMap, BTreeSet};

pub(super) struct Curves<'a> {
    by_motion: BTreeMap<MotionRef, Vec<(f64, f64)>>,
    nonlinear: BTreeSet<MotionRef>,
    // Formula descendants, indexed into the same dependency-ordered couplings.
    analytic: BTreeMap<MotionRef, (MotionRef, usize)>,
    design: &'a Design,
    base: Vec<Vec<f64>>,
    lines: BTreeMap<MotionRef, f64>,
    couplings: Vec<Coupling>,
}

#[derive(Clone, Copy, PartialEq)]
enum Variation {
    Monotone,
    Bounded,
    Unknown,
}

const TOO_MANY: &str = "the table corners need more samples than the sweep can check";
const UNBOUNDED: &str = "the motion of a coupled joint between samples cannot be bounded";

/// Evaluate only as far as the requested motion, in the solver's dependency order.
fn coordinate(
    design: &Design,
    base: &[Vec<f64>],
    lines: &BTreeMap<MotionRef, f64>,
    couplings: &[Coupling],
    m: MotionRef,
    x: f64,
) -> Option<f64> {
    if let Some(by) = lines.get(&m) {
        return Some(x * by);
    }
    let mut q = base.to_vec();
    for (input, by) in lines {
        *q.get_mut(input.joint)?.get_mut(input.component)? = x * by;
    }
    for c in couplings {
        let v = c.apply(design, &mut q)?;
        if c.follower == m {
            return Some(v);
        }
    }
    None
}

/// A second pivot on the same pair of members with identical mate frames has
/// the same turn (opposite if the two operands are reversed), starting at zero.
fn drive_lines(design: &Design, train: &Turned) -> BTreeMap<MotionRef, f64> {
    use crate::mechanism::EdgeMotion;
    let j = train.driver.joint;
    let mut lines = BTreeMap::from([(train.driver, 1.)]);
    if !design.mech_joints[j].kind.table().axial_turn() {
        return lines;
    }
    for edge in &train.walk.tree {
        let EdgeMotion::Joint {
            joint,
            from_is_a,
            f_from,
            f_to,
        } = &edge.motion
        else {
            continue;
        };
        if *joint != j {
            continue;
        }
        for cut in &train.walk.cuts {
            let Some(k) = cut.joint else { continue };
            let kind = design.mech_joints[k].kind;
            let Some(turn) = kind.motion(k, crate::joint_table::Motion::About(2)) else {
                continue;
            };
            if !kind.table().axial_turn()
                || !train.walk.leads(turn)
                || train.walk.coupling(turn).is_some()
            {
                continue;
            }
            let same = (edge.parent, edge.child) == (cut.member_a, cut.member_b);
            let reversed = (edge.parent, edge.child) == (cut.member_b, cut.member_a);
            if (same && *f_from == cut.f_a && *f_to == cut.f_b)
                || (reversed && *f_from == cut.f_b && *f_to == cut.f_a)
            {
                lines.insert(turn, if same == *from_is_a { 1. } else { -1. });
            }
        }
    }
    lines
}

/// A train is monotone in one moving pivot or one moving rack.
fn single_input(c: &Coupling, train: &Turned) -> Option<MotionRef> {
    let mut moving = c.sources().filter(|&j| !train.fixed(j));
    let j = moving.next()?;
    moving.next().is_none().then_some(j)
}

impl<'a> Curves<'a> {
    pub fn of(
        design: &'a Design,
        train: &Turned,
        (lo, hi): (f64, f64),
        base: &[Vec<f64>],
    ) -> Result<Self, &'static str> {
        let lines = drive_lines(design, train);
        let mut out = Self {
            by_motion: lines
                .iter()
                .map(|(&m, &by)| (m, vec![(lo, lo * by), (hi, hi * by)]))
                .collect(),
            nonlinear: BTreeSet::new(),
            analytic: BTreeMap::new(),
            design,
            base: base.to_vec(),
            lines,
            couplings: train.walk.couplings.clone(),
        };
        for (index, c) in train.walk.couplings.iter().enumerate() {
            let input = match c.prescribed {
                Some((_, m)) => m,
                None => match single_input(c, train) {
                    Some(j) => j,
                    None => continue,
                },
            };
            let Some(source) = out.by_motion.get(&input) else {
                continue;
            };
            let formula = c
                .prescribed
                .is_some_and(|(i, _)| matches!(design.couples[i].law, Law::Formula(_)));
            if formula || out.analytic.contains_key(&input) {
                out.analytic.insert(c.follower, (input, index));
                out.nonlinear.insert(c.follower);
            }
            let mut curve = Vec::new();
            for w in source.windows(2) {
                let [(a, u), (b, v)] = [w[0], w[1]];
                let at = |x| c.at(design, base, Some((input, x)));
                if curve.is_empty() {
                    curve.push((a, at(u).ok_or(UNBOUNDED)?));
                }
                if let Some((i, _)) = c.prescribed {
                    let law = &design.couples[i].law;
                    let mut cuts = law.breakpoints(u.min(v), u.max(v));
                    while let Some(x) = if u < v { cuts.next() } else { cuts.next_back() } {
                        let y = law.value(x).ok_or(UNBOUNDED)?;
                        let q = if out.nonlinear.contains(&input) {
                            crossing([(a, u), (b, v)], x, |q| out.at(input, q)).ok_or(UNBOUNDED)?
                        } else {
                            a + (b - a) * ((x - u) / (v - u))
                        };
                        if !(q > a.min(b) && q < a.max(b)) {
                            return Err(UNBOUNDED);
                        }
                        curve.push((q, y));
                        if curve.len() >= MAX_SAMPLES {
                            return Err(TOO_MANY);
                        }
                    }
                }
                curve.push((b, at(v).ok_or(UNBOUNDED)?));
            }
            if curve.windows(2).any(|w| !segment_rate(w).is_finite()) {
                return Err(UNBOUNDED);
            }
            let curved = c
                .racks
                .iter()
                .chain(&c.inverse)
                .any(|r| !design.rack_drives[r.drive].frames.straight());
            if curved || out.nonlinear.contains(&input) {
                out.nonlinear.insert(c.follower);
            }
            out.by_motion.insert(c.follower, curve);
        }
        if lo > hi {
            for points in out.by_motion.values_mut() {
                points.reverse();
            }
        }
        Ok(out)
    }

    fn at(&self, m: MotionRef, x: f64) -> Option<f64> {
        coordinate(self.design, &self.base, &self.lines, &self.couplings, m, x)
    }

    /// The endpoints and every change of direction or rate in the interval.
    pub fn positions(&self, motion: MotionRef, [a, b]: [f64; 2]) -> Option<Vec<f64>> {
        let points = self.by_motion.get(&motion)?;
        let (lo, hi) = (a.min(b), a.max(b));
        if self.analytic.contains_key(&motion) {
            let (b, variation) = self.enclose(motion, lo, hi)?;
            return (variation == Variation::Monotone).then(|| vec![b.value.lo, b.value.hi]);
        }
        let mut values = vec![self.at(motion, lo)?];
        let k = points.partition_point(|p| p.0 <= lo);
        values.extend(points[k..].iter().take_while(|p| p.0 < hi).map(|p| p.1));
        values.push(self.at(motion, hi)?);
        Some(values)
    }

    pub fn nonlinear(&self) -> bool {
        !self.analytic.is_empty()
    }

    pub fn split(&self, design: &Design, qs: &mut Vec<f64>) -> Result<(), &'static str> {
        let backwards = qs.first() > qs.last();
        if backwards {
            qs.reverse();
        }
        for curve in self.by_motion.values() {
            if curve.len() <= 2 {
                continue;
            }
            qs.extend(curve.iter().map(|p| p.0));
            qs.sort_by(f64::total_cmp);
            qs.dedup();
            if qs.len() > MAX_SAMPLES {
                return Err(TOO_MANY);
            }
        }
        if self.analytic.is_empty() {
            if backwards {
                qs.reverse();
            }
            return Ok(());
        }
        // Every subdivision used to decide a joint limit becomes a sweep sample.
        let mut pending = qs.windows(2).map(|w| (w[0], w[1], 0)).collect::<Vec<_>>();
        let mut open = false;
        while let Some((a, b, depth)) = pending.pop() {
            let needs_cut = self.analytic.keys().any(|&m| {
                let Some((Bounds { value: v, .. }, _)) = self.enclose(m, a, b) else {
                    return true;
                };
                let Some((lo, hi)) = design.motion_coordinate(m.slot(design)).range else {
                    return false;
                };
                let outside = |x| super::outside(x, (lo, hi));
                (outside(v.lo) || outside(v.hi))
                    && ![a, b]
                        .into_iter()
                        .any(|x| self.at(m, x).is_some_and(outside))
            });
            if needs_cut {
                let mid = a.midpoint(b);
                if depth >= SUBDIVISION_DEPTH || qs.len() >= MAX_SAMPLES || mid <= a || mid >= b {
                    open = true;
                    continue;
                }
                qs.push(mid);
                pending.push((mid, b, depth + 1));
                pending.push((a, mid, depth + 1));
            }
        }
        qs.sort_by(f64::total_cmp);
        if backwards {
            qs.reverse();
        }
        if open {
            Err(UNBOUNDED)
        } else {
            Ok(())
        }
    }
}

impl Curves<'_> {
    fn enclose(&self, mut m: MotionRef, a: f64, b: f64) -> Option<(Bounds, Variation)> {
        let mut path = Vec::new();
        for _ in 0..self.analytic.len() {
            let Some(&(parent, i)) = self.analytic.get(&m) else {
                break;
            };
            path.push((parent, &self.couplings[i]));
            m = parent;
        }
        let mut value = Interval::point(self.at(m, a)?).hull(Interval::point(self.at(m, b)?));
        let mut variation = Variation::Monotone;
        for &(x, y) in self.by_motion.get(&m)? {
            if x > a && x < b {
                variation = Variation::Bounded;
                value = value.hull(Interval::point(y));
            }
        }
        let mut total = Bounds {
            value,
            slope: Interval::point(1.),
            join_error: 0.,
        };
        for (input, c) in path.into_iter().rev() {
            let v = total.value;
            let next = if let Some((i, _)) = c.prescribed {
                self.design.couples[i].law.bounds(v.lo, v.hi)?
            } else {
                let at = |x| c.at(self.design, &self.base, Some((input, x)));
                let value = Interval::point(at(v.lo)?).hull(Interval::point(at(v.hi)?));
                if c.racks
                    .iter()
                    .chain(&c.inverse)
                    .any(|r| !self.design.rack_drives[r.drive].frames.straight())
                {
                    // A monotone roll maps a one-way stroke to one sweep of its image.
                    // With reversals its image alone cannot bound the accumulated roll.
                    if variation != Variation::Monotone {
                        variation = Variation::Unknown;
                    }
                    Bounds {
                        value,
                        slope: Interval::point(0.),
                        join_error: (value.hi - value.lo).next_up(),
                    }
                } else {
                    let mut rates = crate::mechanism::drawn(self.design);
                    *rates.get_mut(input.joint)?.get_mut(input.component)? = 1.;
                    let (rate, _) = c.tangent(self.design, &self.base, &rates, false)?;
                    Bounds {
                        value,
                        slope: Interval::point(rate),
                        join_error: 0.,
                    }
                }
            };
            if variation == Variation::Monotone && next.slope.lo < 0. && next.slope.hi > 0. {
                variation = Variation::Bounded;
            }
            total = Bounds {
                value: next.value,
                slope: total.slope * next.slope,
                join_error: ((next.slope.abs_max() * total.join_error).next_up() + next.join_error)
                    .next_up(),
            };
        }
        (total.slope.finite() && total.join_error.is_finite()).then_some((total, variation))
    }

    pub fn excursion(&self, motion: MotionRef) -> Option<f64> {
        let points = self.by_motion.get(&motion)?;
        if self.analytic.contains_key(&motion) {
            return Some(
                self.enclose(motion, points.first()?.0, points.last()?.0)
                    .map_or(f64::INFINITY, |(b, _)| (b.value.hi - b.value.lo).next_up()),
            );
        }
        let lo = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let hi = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        Some(hi - lo)
    }

    pub fn travel(&self, motion: MotionRef, [a, b]: [f64; 2]) -> Option<(f64, f64)> {
        let m = motion;
        if self.analytic.contains_key(&m) {
            let mut root = m;
            for _ in 0..self.analytic.len() {
                let Some(&(parent, _)) = self.analytic.get(&root) else {
                    break;
                };
                root = parent;
            }
            let Some((bounds, Variation::Bounded | Variation::Monotone)) =
                self.enclose(m, a.min(b), a.max(b))
            else {
                return Some((f64::INFINITY, f64::INFINITY));
            };
            let width = self.piece_travel(root, [a, b])?.next_up();
            let speed = bounds.slope.abs_max();
            let run = ((width * speed).next_up() + 2. * bounds.join_error).next_up();
            let bend = if self.nonlinear.contains(&root) {
                run
            } else {
                ((bounds.slope.hi - bounds.slope.lo).next_up() * width * 0.25 + bounds.join_error)
                    .next_up()
            };
            return Some((run, bend));
        }
        self.piece_travel(motion, [a, b]).map(|t| (t, 0.))
    }

    fn piece_travel(&self, motion: MotionRef, [a, b]: [f64; 2]) -> Option<f64> {
        let points = self.by_motion.get(&motion)?;
        let k = points
            .partition_point(|p| p.0 <= a.min(b))
            .saturating_sub(1);
        let pieces = points[k..].windows(2).take_while(|w| w[0].0 < a.max(b));
        let run = (b - a).abs();
        if self.nonlinear.contains(&motion) {
            // Between consecutive knots a single rack's roll and its inverse are monotone.
            let Some(values) = self.positions(motion, [a, b]) else {
                return Some(f64::INFINITY);
            };
            return Some(values.windows(2).map(|w| (w[1] - w[0]).abs()).sum());
        }
        Some(run * pieces.map(|w| segment_rate(w).abs()).fold(0., f64::max))
    }
}

impl Curves<'_> {
    /// A loop can reverse between samples. These additional poses can show a failure,
    /// but every sweep using them remains indeterminate in the absence of a bound.
    pub fn probe_unknown(
        &self,
        design: &Design,
        train: &Turned,
        qs: &mut Vec<f64>,
        mut pose: impl FnMut(f64) -> Option<Vec<Vec<f64>>>,
    ) -> bool {
        let missing = train.walk.couplings.iter().filter_map(|c| {
            let (i, m) = c.prescribed?;
            if self.by_motion.contains_key(&m) || train.fixed(m) {
                return None;
            }
            let law = &design.couples[i].law;
            (!matches!(law, Law::Ratio(_))).then_some((m, law))
        });
        let mut open = false;
        let mut budget = super::MAX_SAMPLES * 8;
        for (m, law) in missing {
            if !open {
                let mid: Vec<_> = qs
                    .windows(2)
                    .take(super::MAX_SAMPLES.saturating_sub(qs.len()))
                    .map(|w| 0.5 * (w[0] + w[1]))
                    .collect();
                qs.extend(mid);
                qs.sort_by(f64::total_cmp);
                open = true;
            }
            let mut read = |x| {
                budget = budget.checked_sub(1)?;
                pose(x)?.get(m.joint)?.get(m.component).copied()
            };
            let at: Vec<_> = qs.iter().map(|&x| read(x)).collect();
            let mut extra = Vec::new();
            'interval: for (w, v) in qs.windows(2).zip(at.windows(2)) {
                let [Some(a), Some(b)] = [v[0], v[1]] else {
                    continue;
                };
                for target in law.breakpoints(a.min(b), a.max(b)) {
                    if qs.len() + extra.len() >= super::MAX_SAMPLES {
                        break 'interval;
                    }
                    let Some(q) = crossing([(w[0], a), (w[1], b)], target, &mut read) else {
                        break 'interval;
                    };
                    extra.push(q);
                }
            }
            qs.extend(extra);
            qs.sort_by(f64::total_cmp);
            qs.dedup();
            if budget == 0 || qs.len() >= super::MAX_SAMPLES {
                break;
            }
        }
        open
    }
}

/// Driver coordinate of a crossing bracketed by two (driver, leader) points.
fn crossing(
    [(mut a, u), (mut b, v)]: [(f64, f64); 2],
    target: f64,
    mut read: impl FnMut(f64) -> Option<f64>,
) -> Option<f64> {
    if target == u {
        return Some(a);
    }
    if target == v {
        return Some(b);
    }
    for _ in 0..56 {
        let mid = 0.5 * (a + b);
        if mid == a || mid == b {
            break;
        }
        let y = read(mid)?;
        if y == target {
            return Some(mid);
        }
        if (y < target) == (u < v) {
            a = mid;
        } else {
            b = mid;
        }
    }
    Some(0.5 * (a + b))
}

/// A continuous leader visits every input between its extrema. Keep just two
/// witnesses per motion so checking all knots never multiplies two table sizes.
pub(super) fn range_failures(
    design: &Design,
    train: &Turned,
    (lo, hi): (f64, f64),
    base: &[Vec<f64>],
) -> Vec<(usize, f64, f64)> {
    let lines = drive_lines(design, train);
    let mut spans: BTreeMap<_, _> = lines
        .iter()
        .map(|(&m, &by)| (m, [(lo, lo * by), (hi, hi * by)]))
        .collect();
    let mut out = Vec::new();
    if train.driver.get(base).is_none() {
        return out;
    }
    for c in &train.walk.couplings {
        let Some((i, leader)) = c.prescribed else {
            if let Some(input) = single_input(c, train) {
                if let Some(&[(a, u), (b, v)]) = spans.get(&input) {
                    if let (Some(x), Some(y)) = (
                        c.at(design, base, Some((input, u))),
                        c.at(design, base, Some((input, v))),
                    ) {
                        spans.insert(c.follower, [(a, x), (b, y)]);
                    }
                }
            }
            continue;
        };
        let Some(&span) = spans.get(&leader) else {
            continue;
        };
        let Some(mut ends) = design.couples[i].law.extrema(span[0].1, span[1].1) else {
            continue;
        };
        let mut known = true;
        for (x, _) in &mut ends {
            if let Some(by) = lines.get(&leader) {
                *x *= by;
                continue;
            }
            if let Some(at) = crossing(span, *x, |v| {
                coordinate(design, base, &lines, &train.walk.couplings, leader, v)
            }) {
                *x = at;
            } else {
                known = false;
            }
        }
        if !known {
            continue;
        }
        spans.insert(c.follower, ends);
        let slot = c.follower.slot(design);
        if let Some(range) = design.motion_coordinate(slot).range {
            let excess = |y: f64| (range.0 - y).max(y - range.1);
            let worst = if excess(ends[0].1) > excess(ends[1].1) {
                ends[0]
            } else {
                ends[1]
            };
            if super::outside(worst.1, range) {
                out.push((slot, worst.0, worst.1));
            }
        }
    }
    out
}
