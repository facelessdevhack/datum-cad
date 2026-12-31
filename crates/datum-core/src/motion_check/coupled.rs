//! Monotone stretches of follower motion in the swept driver's coordinates (mm or radians).

use super::along::Turned;
use super::MAX_SAMPLES;
use crate::ir::{Design, MotionRef};
use crate::mechanism::couple::{slope, Law};
use crate::mechanism::gears::Coupling;
use std::collections::{BTreeMap, BTreeSet};

pub(super) struct Curves<'a> {
    by_motion: BTreeMap<MotionRef, Vec<(f64, f64)>>,
    nonlinear: BTreeSet<MotionRef>,
    design: &'a Design,
    base: Vec<Vec<f64>>,
    lines: BTreeMap<MotionRef, f64>,
    couplings: Vec<Coupling>,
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
        if c.target() == m {
            return Some(v);
        }
    }
    None
}

fn first(joint: usize) -> MotionRef {
    MotionRef {
        joint,
        component: 0,
    }
}

/// A second pivot on the same pair of members with identical mate frames has
/// the same turn (opposite if the two operands are reversed), starting at zero.
fn drive_lines(design: &Design, train: &Turned, j: usize) -> BTreeMap<MotionRef, f64> {
    use crate::mechanism::EdgeMotion;
    let mut lines = BTreeMap::from([(first(j), 1.)]);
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
            if !design.mech_joints[k].kind.table().axial_turn()
                || !train.walk.leads(k)
                || train.walk.couplings.iter().any(|c| c.follower == k)
            {
                continue;
            }
            let same = (edge.parent, edge.child) == (cut.member_a, cut.member_b);
            let reversed = (edge.parent, edge.child) == (cut.member_b, cut.member_a);
            if (same && *f_from == cut.f_a && *f_to == cut.f_b)
                || (reversed && *f_from == cut.f_b && *f_to == cut.f_a)
            {
                lines.insert(first(k), if same == *from_is_a { 1. } else { -1. });
            }
        }
    }
    lines
}

/// A train is monotone in one moving pivot or one moving rack.
fn single_input(c: &Coupling, train: &Turned) -> Option<usize> {
    let mut moving = c.sources().filter(|&j| !train.is_still(j));
    let j = moving.next()?;
    moving.next().is_none().then_some(j)
}

impl<'a> Curves<'a> {
    pub fn of(
        design: &'a Design,
        train: &Turned,
        j: usize,
        (lo, hi): (f64, f64),
        base: &[Vec<f64>],
    ) -> Result<Self, &'static str> {
        let lines = drive_lines(design, train, j);
        let mut out = Self {
            by_motion: lines
                .iter()
                .map(|(&m, &by)| (m, vec![(lo, lo * by), (hi, hi * by)]))
                .collect(),
            nonlinear: BTreeSet::new(),
            design,
            base: base.to_vec(),
            lines,
            couplings: train.walk.couplings.clone(),
        };
        for c in &train.walk.couplings {
            let input = match c.prescribed {
                Some((_, m, _)) => m,
                None => match single_input(c, train) {
                    Some(j) => first(j),
                    None => continue,
                },
            };
            let Some(source) = out.by_motion.get(&input) else {
                continue;
            };
            let mut curve = Vec::new();
            for w in source.windows(2) {
                let [(a, u), (b, v)] = [w[0], w[1]];
                let at = |x| {
                    if let Some((i, _, _)) = c.prescribed {
                        design.couples[i].law.value(x)
                    } else {
                        c.at(design, base, Some((input.joint, x)))
                    }
                };
                if curve.is_empty() {
                    curve.push((a, at(u).ok_or(UNBOUNDED)?));
                }
                if let Some((i, _, _)) = c.prescribed {
                    if let Law::Table(points) = &design.couples[i].law {
                        let start = points.partition_point(|p| p.0 <= u.min(v));
                        let end = points.partition_point(|p| p.0 < u.max(v));
                        for k in start..end {
                            let (x, y) = points[if u < v { k } else { end - 1 - (k - start) }];
                            let q = if out.nonlinear.contains(&input) {
                                crossing([(a, u), (b, v)], x, |q| out.at(input, q))
                                    .ok_or(UNBOUNDED)?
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
                }
                curve.push((b, at(v).ok_or(UNBOUNDED)?));
            }
            if curve.windows(2).any(|w| !slope(w).is_finite()) {
                return Err(UNBOUNDED);
            }
            let curved = c
                .racks
                .iter()
                .chain(&c.inverse)
                .any(|r| !design.rack_drives[r.drive].frames.straight());
            if curved || out.nonlinear.contains(&input) {
                out.nonlinear.insert(c.target());
            }
            out.by_motion.insert(c.target(), curve);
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
    pub fn positions(&self, joint: usize, [a, b]: [f64; 2]) -> Option<Vec<f64>> {
        let points = self.first(joint)?;
        let (lo, hi) = (a.min(b), a.max(b));
        let mut values = vec![self.at(first(joint), lo)?];
        let k = points.partition_point(|p| p.0 <= lo);
        values.extend(points[k..].iter().take_while(|p| p.0 < hi).map(|p| p.1));
        values.push(self.at(first(joint), hi)?);
        Some(values)
    }

    pub fn split(&self, qs: &mut Vec<f64>) -> Result<(), &'static str> {
        let backwards = qs.first() > qs.last();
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
        if backwards {
            qs.reverse();
        }
        Ok(())
    }
}

impl Curves<'_> {
    fn first(&self, joint: usize) -> Option<&[(f64, f64)]> {
        self.by_motion
            .get(&MotionRef {
                joint,
                component: 0,
            })
            .map(Vec::as_slice)
    }

    pub fn excursion(&self, joint: usize) -> Option<f64> {
        let points = self.first(joint)?;
        let lo = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let hi = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        Some(hi - lo)
    }

    pub fn travel(&self, joint: usize, [a, b]: [f64; 2]) -> Option<f64> {
        let points = self.first(joint)?;
        let k = points
            .partition_point(|p| p.0 <= a.min(b))
            .saturating_sub(1);
        let pieces = points[k..].windows(2).take_while(|w| w[0].0 < a.max(b));
        let run = (b - a).abs();
        if self.nonlinear.contains(&first(joint)) {
            // Between consecutive knots a single rack's roll and its inverse are monotone.
            let Some(values) = self.positions(joint, [a, b]) else {
                return Some(f64::INFINITY);
            };
            return Some(values.windows(2).map(|w| (w[1] - w[0]).abs()).sum());
        }
        Some(run * pieces.map(|w| slope(w).abs()).fold(0., f64::max))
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
            let (i, m, _) = c.prescribed?;
            if self.by_motion.contains_key(&m) || train.is_still(m.joint) {
                return None;
            }
            match &design.couples[i].law {
                Law::Table(points) => Some((m, points)),
                _ => None,
            }
        });
        let mut open = false;
        let mut budget = super::MAX_SAMPLES * 8;
        for (m, points) in missing {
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
                let start = points.partition_point(|p| p.0 <= a.min(b));
                for &(target, _) in points[start..].iter().take_while(|p| p.0 < a.max(b)) {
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
    j: usize,
    (lo, hi): (f64, f64),
    base: &[Vec<f64>],
) -> Vec<(usize, f64, f64)> {
    let lines = drive_lines(design, train, j);
    let mut spans: BTreeMap<_, _> = lines
        .iter()
        .map(|(&m, &by)| (m, [(lo, lo * by), (hi, hi * by)]))
        .collect();
    let mut out = Vec::new();
    if base.get(j).is_none_or(Vec::is_empty) {
        return out;
    }
    for c in &train.walk.couplings {
        let Some((i, leader, component)) = c.prescribed else {
            if let Some(input) = single_input(c, train) {
                if let Some(&[(a, u), (b, v)]) = spans.get(&first(input)) {
                    if let (Some(x), Some(y)) = (
                        c.at(design, base, Some((input, u))),
                        c.at(design, base, Some((input, v))),
                    ) {
                        spans.insert(first(c.follower), [(a, x), (b, y)]);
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
        spans.insert(
            MotionRef {
                joint: c.follower,
                component,
            },
            ends,
        );
        if let Some(range) = design.mech_joints[c.follower]
            .range
            .filter(|_| component == 0)
        {
            let excess = |y: f64| (range.0 - y).max(y - range.1);
            let worst = if excess(ends[0].1) > excess(ends[1].1) {
                ends[0]
            } else {
                ends[1]
            };
            if super::outside(worst.1, range) {
                out.push((c.follower, worst.0, worst.1));
            }
        }
    }
    out
}
