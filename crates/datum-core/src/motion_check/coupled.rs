//! Follower coordinates in the swept driver's units (mm or radians).

use super::{MAX_SAMPLES, SUBDIVISION_DEPTH};
use crate::curve::Bounds;
use crate::ir::{Design, MotionRef};
use crate::mechanism::couple::{bisect, Law};
use crate::mechanism::FastWalk;
use std::collections::BTreeMap;

#[derive(Default)]
pub(super) struct Curves<'a> {
    linear: BTreeMap<MotionRef, Law>,
    after: BTreeMap<MotionRef, (MotionRef, &'a Law)>,
    cuts: Vec<f64>,
}

const TOO_MANY: &str = "the table corners need more samples than the sweep can check";
const UNBOUNDED: &str = "the motion of a coupled joint between samples cannot be bounded";

fn first(joint: usize) -> MotionRef {
    MotionRef {
        joint,
        component: 0,
    }
}

impl<'a> Curves<'a> {
    pub fn of(
        design: &'a Design,
        walk: &FastWalk,
        j: usize,
        (lo, hi): (f64, f64),
        base: &[Vec<f64>],
    ) -> Result<Self, &'static str> {
        let mut out = Self::default();
        out.linear
            .insert(first(j), Law::Table(vec![(lo, lo), (hi, hi)]));
        for c in &walk.couplings {
            if let Some((i, leader, component)) = c.prescribed {
                let next = MotionRef {
                    joint: c.pivot,
                    component,
                };
                let law = &design.couples[i].law;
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
                        if nonlinear {
                            out.cuts.push(q);
                        } else {
                            curve.push((q, law.value(x).ok_or(UNBOUNDED)?));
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
            } else if c.follows(j) && c.racks.iter().all(|r| r.rail != j) {
                let mut q = base.to_vec();
                if q.get(j).is_none_or(Vec::is_empty) {
                    return Err(UNBOUNDED);
                }
                let mut at = |x| {
                    q[j][0] = x;
                    c.value(design, &q)
                };
                out.linear
                    .insert(first(c.pivot), Law::Table(vec![(lo, at(lo)), (hi, at(hi))]));
            }
        }
        Ok(out)
    }

    pub fn nonlinear(&self) -> bool {
        !self.after.is_empty()
    }

    pub fn split(&self, design: &Design, qs: &mut Vec<f64>) -> Result<(), &'static str> {
        qs.extend(&self.cuts);
        for law in self.linear.values() {
            if let Law::Table(curve) = law {
                if curve.len() > 2 {
                    qs.extend(curve.iter().map(|p| p.0));
                }
            }
        }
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
            .try_fold(root.value(x)?, |x, law| law.value(x))
    }

    /// Signed slopes in follower units per swept driver unit, residuals in follower units.
    fn enclose(&self, m: MotionRef, a: f64, b: f64) -> Option<Bounds> {
        let (root, laws) = self.path(m)?;
        let mut total = root.bounds(a, b)?;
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
    pub fn travel(&self, joint: usize, [a, b]: [f64; 2]) -> Option<(f64, f64)> {
        let m = first(joint);
        if self.after.contains_key(&m) {
            let Some(bounds) = self.enclose(m, a.min(b), a.max(b)) else {
                return Some((f64::INFINITY, f64::INFINITY));
            };
            let s = bounds.slope;
            let width = (b - a).abs().next_up();
            let run = (width * s.abs_max()).next_up();
            // The two secants to an interior point at t differ by at most
            // the slope width. Their contribution is weighted by t(1-t) ≤ 1/4.
            let bend = (width * (s.hi - s.lo).next_up()).next_up() * 0.25;
            return Some((
                (run + 2. * bounds.join_error).next_up(),
                (bend + bounds.join_error).next_up(),
            ));
        }
        let law = self.linear.get(&m)?;
        let run = law
            .bounds(a.min(b), a.max(b))
            .map_or(f64::INFINITY, |bnd| (b - a).abs() * bnd.slope.abs_max());
        Some((run, 0.))
    }
}
