//! Piecewise linear follower coordinates in the swept driver's units (mm or radians).

use super::along::Turned;
use super::MAX_SAMPLES;
use crate::ir::{Design, MotionRef};
use crate::mechanism::couple::{slope, Law};
use std::collections::BTreeMap;

#[derive(Default)]
pub(super) struct Curves {
    by_motion: BTreeMap<MotionRef, Vec<(f64, f64)>>,
    rolling: BTreeMap<MotionRef, RollRates>,
}

const TOO_MANY: &str = "the table corners need more samples than the sweep can check";
const UNBOUNDED: &str = "the motion of a coupled joint between samples cannot be bounded";

/// Slopes per mm of rolling advance and the pitch point's distance from the track frame (mm).
struct RollRates {
    slopes: Vec<f64>,
    offset: f64,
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

impl Curves {
    pub fn of(
        design: &Design,
        train: &Turned,
        j: usize,
        (lo, hi): (f64, f64),
        base: &[Vec<f64>],
    ) -> Result<Self, &'static str> {
        let mut out = Self::default();
        let mut racks = BTreeMap::new();
        for (m, by) in drive_lines(design, train, j) {
            out.by_motion.insert(m, vec![(lo, lo * by), (hi, hi * by)]);
        }
        for c in &train.walk.couplings {
            if let Some((i, leader, component)) = c.prescribed {
                let Some(source) = out.by_motion.get(&leader) else {
                    continue;
                };
                let law = &design.couples[i].law;
                if let Some(&rack) = racks.get(&leader) {
                    racks.insert(
                        MotionRef {
                            joint: c.pivot,
                            component,
                        },
                        rack,
                    );
                }
                let mut curve = Vec::new();
                for w in source.windows(2) {
                    let [(a, u), (b, v)] = [w[0], w[1]];
                    if curve.is_empty() {
                        curve.push((a, law.value(u).ok_or(UNBOUNDED)?));
                    }
                    if let Law::Table(points) = law {
                        let start = points.partition_point(|p| p.0 <= u.min(v));
                        let end = points.partition_point(|p| p.0 < u.max(v));
                        for k in start..end {
                            let (x, y) = points[if u < v { k } else { end - 1 - (k - start) }];
                            let q = a + (b - a) * ((x - u) / (v - u));
                            if !(q > a && q < b) {
                                return Err(UNBOUNDED);
                            }
                            curve.push((q, y));
                            if curve.len() >= MAX_SAMPLES {
                                return Err(TOO_MANY);
                            }
                        }
                    }
                    curve.push((b, law.value(v).ok_or(UNBOUNDED)?));
                }
                if curve.windows(2).any(|w| !slope(w).is_finite()) {
                    return Err(UNBOUNDED);
                }
                out.by_motion.insert(
                    MotionRef {
                        joint: c.pivot,
                        component,
                    },
                    curve,
                );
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
                    racks.insert(first(c.pivot), r.drive);
                }
                let mut q = base.to_vec();
                if q.get(j).is_none_or(Vec::is_empty) {
                    return Err(UNBOUNDED);
                }
                let mut at = |x| {
                    q[j][0] = x;
                    c.value(design, &q)
                };
                out.by_motion.insert(
                    first(c.pivot),
                    vec![(domain[0], at(lo)), (domain[1], at(hi))],
                );
            }
        }
        for (m, drive) in racks {
            out.convert_roll(design, j, m, drive, (lo, hi))?;
        }
        Ok(out)
    }

    /// Convert corners from rolling advance to driver coordinates only after composing the laws.
    fn convert_roll(
        &mut self,
        design: &Design,
        j: usize,
        m: MotionRef,
        drive: usize,
        (lo, hi): (f64, f64),
    ) -> Result<(), &'static str> {
        let rail = super::along::path_rail(design, j).ok_or(UNBOUNDED)?;
        let rack = design.rack_drives.get(drive).ok_or(UNBOUNDED)?;
        let points = self.by_motion.get_mut(&m).ok_or(UNBOUNDED)?;
        let slopes: Vec<_> = points.windows(2).map(|w| slope(w).abs()).collect();
        if slopes.iter().any(|x| !x.is_finite()) {
            return Err(UNBOUNDED);
        }
        let (x, y) = rack.pitch_point;
        self.rolling.insert(
            m,
            RollRates {
                slopes,
                offset: x.hypot(y).hypot(rack.pitch_z),
            },
        );
        let last = points.len().saturating_sub(1);
        for (k, (x, _)) in points.iter_mut().enumerate() {
            *x = if k == 0 {
                lo
            } else if k == last {
                hi
            } else {
                rack.s_at(rail, *x, rail.shown(lo.min(hi)), rail.shown(lo.max(hi))) - rail.home
            };
        }
        if points.windows(2).any(|w| w[0].0 >= w[1].0) {
            return Err(UNBOUNDED);
        }
        Ok(())
    }

    pub fn split(&self, qs: &mut Vec<f64>) -> Result<(), &'static str> {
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
        Ok(())
    }
}

impl Curves {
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

    pub fn travel(&self, joint: usize, [a, b]: [f64; 2], turning: f64) -> Option<f64> {
        let points = self.first(joint)?;
        let k = points
            .partition_point(|p| p.0 <= a.min(b))
            .saturating_sub(1);
        let pieces = points[k..].windows(2).take_while(|w| w[0].0 < a.max(b));
        let run = (b - a).abs();
        if let Some(r) = self.rolling.get(&first(joint)) {
            let gain = pieces
                .zip(&r.slopes[k..])
                .map(|(_, rate)| *rate)
                .fold(0., f64::max);
            return Some(gain * (run + r.offset * turning));
        }
        Some(run * pieces.map(|w| slope(w).abs()).fold(0., f64::max))
    }
}

impl Curves {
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
