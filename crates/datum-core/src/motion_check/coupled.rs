//! Piecewise linear follower coordinates in the swept driver's units (mm or radians).

use super::MAX_SAMPLES;
use crate::ir::{Design, MotionRef};
use crate::mechanism::couple::{slope, Law};
use crate::mechanism::FastWalk;
use std::collections::BTreeMap;

#[derive(Default)]
pub(super) struct Curves {
    by_motion: BTreeMap<MotionRef, Vec<(f64, f64)>>,
}

const TOO_MANY: &str = "the table corners need more samples than the sweep can check";
const UNBOUNDED: &str = "the motion of a coupled joint between samples cannot be bounded";

impl Curves {
    pub fn of(
        design: &Design,
        walk: &FastWalk,
        j: usize,
        (lo, hi): (f64, f64),
        base: &[Vec<f64>],
    ) -> Result<Self, &'static str> {
        let mut out = Self::default();
        let first = |joint| MotionRef {
            joint,
            component: 0,
        };
        out.by_motion.insert(first(j), vec![(lo, lo), (hi, hi)]);
        for c in &walk.couplings {
            if let Some((i, leader, component)) = c.prescribed {
                let Some(source) = out.by_motion.get(&leader) else {
                    continue;
                };
                let law = &design.couples[i].law;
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
            } else if c.follows(j) && c.racks.iter().all(|r| r.rail != j) {
                let mut q = base.to_vec();
                if q.get(j).is_none_or(Vec::is_empty) {
                    return Err(UNBOUNDED);
                }
                let mut at = |x| {
                    q[j][0] = x;
                    c.value(design, &q)
                };
                out.by_motion
                    .insert(first(c.pivot), vec![(lo, at(lo)), (hi, at(hi))]);
            }
        }
        Ok(out)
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

    pub fn slope(&self, joint: usize, [a, b]: [f64; 2]) -> Option<f64> {
        let points = self.first(joint)?;
        let k = points
            .partition_point(|p| p.0 <= a.min(b))
            .saturating_sub(1);
        let pieces = points[k..].windows(2).take_while(|w| w[0].0 < a.max(b));
        Some(pieces.map(|w| slope(w).abs()).fold(0., f64::max))
    }
}
