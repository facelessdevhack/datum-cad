//! Follower coordinates in the swept driver's units (mm or radians).

use super::along::Turned;
use super::{MAX_SAMPLES, SUBDIVISION_DEPTH};
use crate::curve::Bounds;
use crate::ir::{Design, MotionRef};
use crate::mechanism::couple::{bisect, Law};
use crate::path_rail::{PathRailSpec, RackDrive};
use std::collections::BTreeMap;

#[derive(Default)]
pub(super) struct Curves<'a> {
    linear: BTreeMap<MotionRef, Law>,
    after: BTreeMap<MotionRef, (MotionRef, &'a Law)>,
    cuts: Vec<f64>,
    rolling: BTreeMap<MotionRef, (&'a RackDrive, &'a PathRailSpec)>,
}

const TOO_MANY: &str = "the table corners need more samples than the sweep can check";
const UNBOUNDED: &str = "the motion of a coupled joint between samples cannot be bounded";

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
                || train.walk.couplings.iter().any(|c| c.pivot == k)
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

impl<'a> Curves<'a> {
    fn input(&self, m: MotionRef, x: f64) -> Option<f64> {
        match self.rolling.get(&m) {
            Some((rack, rail)) => rack.rolled(rail, rail.shown(x)),
            None => Some(x),
        }
    }

    fn driver(&self, m: MotionRef, x: f64, (lo, hi): (f64, f64)) -> f64 {
        match self.rolling.get(&m) {
            Some((rack, rail)) => rack.s_at(rail, x, rail.shown(lo), rail.shown(hi)) - rail.home,
            None => x,
        }
    }

    pub fn of(
        design: &'a Design,
        train: &Turned,
        j: usize,
        (lo, hi): (f64, f64),
        base: &[Vec<f64>],
    ) -> Result<Self, &'static str> {
        let mut out = Self::default();
        for (m, by) in drive_lines(design, train, j) {
            out.linear
                .insert(m, Law::Table(vec![(lo, lo * by), (hi, hi * by)]));
        }
        for c in &train.walk.couplings {
            if let Some((i, leader, component)) = c.prescribed {
                let next = MotionRef {
                    joint: c.pivot,
                    component,
                };
                let law = &design.couples[i].law;
                if let Some(&roll) = out.rolling.get(&leader) {
                    out.rolling.insert(next, roll);
                }
                if out.after.contains_key(&leader) {
                    out.after.insert(next, (leader, law));
                    continue;
                }
                let Some(Law::Table(source)) = out.linear.get(&leader) else {
                    continue;
                };
                let nonlinear = matches!(law, Law::Formula(_));
                let mut curve = Vec::new();
                for w in source.windows(2) {
                    let [(a, u), (b, v)] = [w[0], w[1]];
                    if !nonlinear && curve.is_empty() {
                        curve.push((a, law.value(u).ok_or(UNBOUNDED)?));
                    }
                    let mut cuts = law.breakpoints(u.min(v), u.max(v));
                    while let Some(x) = if u < v { cuts.next() } else { cuts.next_back() } {
                        let q = a + (b - a) * ((x - u) / (v - u));
                        if !(q > a && q < b) {
                            return Err(UNBOUNDED);
                        }
                        out.cuts.push(out.driver(leader, q, (lo, hi)));
                        if !nonlinear {
                            curve.push((q, law.value(x).ok_or(UNBOUNDED)?));
                        }
                        if out.cuts.len() >= MAX_SAMPLES {
                            out.cuts.sort_by(f64::total_cmp);
                            out.cuts.dedup();
                        }
                        if curve.len() >= MAX_SAMPLES || out.cuts.len() >= MAX_SAMPLES {
                            return Err(TOO_MANY);
                        }
                    }
                    if !nonlinear {
                        curve.push((b, law.value(v).ok_or(UNBOUNDED)?));
                    }
                }
                if nonlinear {
                    out.after.insert(next, (leader, law));
                } else {
                    let linear = Law::Table(curve);
                    linear.full_table().ok_or(UNBOUNDED)?;
                    out.linear.insert(next, linear);
                }
            } else if c.follows(j) && c.sources().all(|s| s == j || train.is_still(s)) {
                let mut active = c.racks.iter().filter(|r| r.rail == j);
                let mut domain = [lo, hi];
                if let Some(r) = active.next() {
                    if active.next().is_some() {
                        continue;
                    }
                    let rail = super::along::path_rail(design, j).ok_or(UNBOUNDED)?;
                    let rack = design.rack_drives.get(r.drive).ok_or(UNBOUNDED)?;
                    for x in &mut domain {
                        *x = rack.rolled(rail, rail.shown(*x)).ok_or(UNBOUNDED)?;
                    }
                    out.rolling.insert(first(c.pivot), (rack, rail));
                }
                let mut q = base.to_vec();
                if q.get(j).is_none_or(Vec::is_empty) {
                    return Err(UNBOUNDED);
                }
                let mut at = |x| {
                    q[j][0] = x;
                    c.value(design, &q)
                };
                out.linear.insert(
                    first(c.pivot),
                    Law::Table(vec![(domain[0], at(lo)), (domain[1], at(hi))]),
                );
            }
        }
        Ok(out)
    }

    pub fn nonlinear(&self) -> bool {
        !self.after.is_empty()
    }

    pub fn split(&self, design: &Design, qs: &mut Vec<f64>) -> Result<(), &'static str> {
        qs.extend(&self.cuts);
        qs.sort_by(f64::total_cmp);
        qs.dedup();
        if qs.len() > MAX_SAMPLES {
            return Err(TOO_MANY);
        }
        if self.after.is_empty() {
            return Ok(());
        }

        for &(m, law) in self.after.values() {
            if !self.after.contains_key(&m) || matches!(law, Law::Ratio(_)) {
                continue;
            }
            let mut added = Vec::new();
            for w in qs.windows(2) {
                let (a, b) = (w[0], w[1]);
                let (Some(u), Some(v)) = (self.at(m, a), self.at(m, b)) else {
                    continue;
                };
                for x in law.breakpoints(u.min(v), u.max(v)) {
                    if let Some(t) = bisect(a, b, u, x, |q| self.at(m, q)) {
                        added.push(t);
                        if qs.len() + added.len() > MAX_SAMPLES {
                            return Err(TOO_MANY);
                        }
                    }
                }
            }
            qs.extend(added);
            qs.sort_by(f64::total_cmp);
            qs.dedup();
        }
        // Every subdivision used to decide a joint limit becomes a sweep sample.
        let mut pending = qs.windows(2).map(|w| (w[0], w[1], 0)).collect::<Vec<_>>();
        let mut open = false;
        while let Some((a, b, depth)) = pending.pop() {
            let needs_cut = self.after.keys().any(|&m| {
                let Some(Bounds { value: v, .. }) = self.enclose(m, a, b) else {
                    return true;
                };
                let Some((lo, hi)) = design.mech_joints[m.joint]
                    .range
                    .filter(|_| m.component == 0)
                else {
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
        if open {
            Err(UNBOUNDED)
        } else {
            Ok(())
        }
    }

    fn path(&self, mut m: MotionRef) -> Option<(&Law, Vec<&Law>)> {
        let mut laws = Vec::new();
        for _ in 0..self.after.len() {
            let Some(&(parent, law)) = self.after.get(&m) else {
                break;
            };
            laws.push(law);
            m = parent;
        }
        Some((self.linear.get(&m)?, laws))
    }

    fn at(&self, m: MotionRef, x: f64) -> Option<f64> {
        let (root, laws) = self.path(m)?;
        laws.into_iter()
            .rev()
            .try_fold(root.value(self.input(m, x)?)?, |x, law| law.value(x))
    }

    /// Signed slopes in follower units per swept driver unit, residuals in follower units.
    fn enclose(&self, m: MotionRef, a: f64, b: f64) -> Option<Bounds> {
        let (root, laws) = self.path(m)?;
        let mut total = root.bounds(self.input(m, a)?, self.input(m, b)?)?;
        for law in laws.into_iter().rev() {
            let b = law.bounds(total.value.lo, total.value.hi)?;
            let speed = b.slope.abs_max();
            total = Bounds {
                value: b.value,
                slope: total.slope * b.slope,
                join_error: ((speed * total.join_error).next_up() + b.join_error).next_up(),
            };
        }
        (total.slope.finite() && total.join_error.is_finite()).then_some(total)
    }

    pub fn excursion(&self, joint: usize, range: (f64, f64)) -> Option<f64> {
        let m = first(joint);
        if self.after.contains_key(&m) {
            return Some(
                self.enclose(m, range.0, range.1)
                    .map_or(f64::INFINITY, |b| (b.value.hi - b.value.lo).next_up()),
            );
        }
        let v = self.linear.get(&m)?.full_table()?.value;
        Some(v.hi - v.lo)
    }

    /// Twice the travel from the nearer endpoint, and the deviation from a
    /// straight interpolation for contact splitting, both in follower units.
    pub fn travel(&self, joint: usize, [a, b]: [f64; 2], turning: f64) -> Option<(f64, f64)> {
        let m = first(joint);
        if !self.after.contains_key(&m) && !self.linear.contains_key(&m) {
            return None;
        }
        let Some(bounds) = self.enclose(m, a.min(b), a.max(b)) else {
            return Some((f64::INFINITY, f64::INFINITY));
        };
        let offset = self.rolling.get(&m).map_or(0., |(rack, _)| {
            let (x, y) = rack.pitch_point;
            x.hypot(y).hypot(rack.pitch_z)
        });
        let width = (b - a).abs() + offset * turning;
        let s = bounds.slope;
        if !self.after.contains_key(&m) {
            return Some((width * s.abs_max(), 0.));
        }
        let run = (width.next_up() * s.abs_max()).next_up();
        let bend = (width.next_up() * (s.hi - s.lo).next_up()).next_up() * 0.25;
        Some((
            (run + 2. * bounds.join_error).next_up(),
            (bend + bounds.join_error).next_up(),
        ))
    }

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
            if self.linear.contains_key(&m)
                || self.after.contains_key(&m)
                || train.is_still(m.joint)
            {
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
    let mut q = base.to_vec();
    if q.get(j).is_none_or(Vec::is_empty) {
        return out;
    }
    for c in &train.walk.couplings {
        let Some((i, leader, component)) = c.prescribed else {
            if c.follows(j)
                && c.sources().all(|s| s == j || train.is_still(s))
                && c.racks.iter().filter(|r| r.rail == j).count() <= 1
            {
                spans.insert(
                    first(c.pivot),
                    [lo, hi].map(|x| {
                        q[j][0] = x;
                        (x, c.value(design, &q))
                    }),
                );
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
                for (m, by) in &lines {
                    q[m.joint][m.component] = v * by;
                }
                train.walk.couple(design, &mut q);
                q.get(leader.joint)?.get(leader.component).copied()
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
                joint: c.pivot,
                component,
            },
            ends,
        );
        if let Some(range) = design.mech_joints[c.pivot].range.filter(|_| component == 0) {
            let excess = |y: f64| (range.0 - y).max(y - range.1);
            let worst = if excess(ends[0].1) > excess(ends[1].1) {
                ends[0]
            } else {
                ends[1]
            };
            if super::outside(worst.1, range) {
                out.push((c.pivot, worst.0, worst.1));
            }
        }
    }
    out
}
